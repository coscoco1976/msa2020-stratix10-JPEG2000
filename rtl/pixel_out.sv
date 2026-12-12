`default_nettype none

// Pixel output stage: IDWT samples of the three components of one pixel ->
// inverse component transform -> rounding -> DC level shift -> clamp.
//
// Input: one pixel per beat, component c in in_s[c*DW +: DW] (two's
// complement, the in-place result of idwt97: 9/7 samples carry FRAC fraction
// bits, 5/3 samples are integers). With cfg_ncomp = 1 only component 0 is
// used.
//
// Numerics (bit-exact with tools/j2kref pixel_px):
//   cfg_mct = 1, 5/3 (RCT):  G = Y - ((Cb + Cr) >> 2), R = Cr + G, B = Cb + G
//   cfg_mct = 1, 9/7 (ICT):  R = Y + fx(Cr, 1.402)
//                            G = Y - fx(Cb, 0.34413) - fx(Cr, 0.71414)
//                            B = Y + fx(Cb, 1.772)
//     fx(a, c) = (a * round(c * 2^CFRAC) + 2^(CFRAC-1)) >>> CFRAC, the same
//     product idwt97 uses for its lifting steps
//   9/7: x = (x + 2^(FRAC-1)) >>> FRAC
//   unsigned component: x += 2^(prec-1), clamp to [0, 2^prec - 1]
//   signed component:   clamp to [-2^(prec-1), 2^(prec-1) - 1]
// Output: 16 bits per component, out_pix[c*16 +: 16] (two's complement for
// signed components).
//
// Handshake: valid/ready on both sides, two pipeline stages, one pixel per
// cycle while out_ready is high.
module pixel_out #(
    parameter integer DW    = 27,
    parameter integer FRAC  = 8,
    parameter integer CFRAC = 20
) (
    input  wire            clk,
    input  wire            rst,

    input  wire [1:0]      cfg_ncomp,
    input  wire            cfg_rev,
    input  wire            cfg_mct,
    input  wire [3*5-1:0]  cfg_prec,
    input  wire [2:0]      cfg_signed,

    input  wire            in_valid,
    output wire            in_ready,
    input  wire [3*DW-1:0] in_s,

    output reg             out_valid,
    input  wire            out_ready,
    output reg  [3*16-1:0] out_pix
);
    localparam integer CW = CFRAC + 3;           // constants < 2^(CFRAC+1), signed
    localparam integer XW = DW + 4;              // headroom for the sums
    localparam integer PW = DW + CW + 1;

    function automatic signed [CW-1:0] qc(input real v);
        qc = CW'($rtoi(v * (2.0 ** CFRAC) + 0.5));
    endfunction
    localparam signed [CW-1:0] C_RV = qc(1.402);
    localparam signed [CW-1:0] C_GU = qc(0.34413);
    localparam signed [CW-1:0] C_GV = qc(0.71414);
    localparam signed [CW-1:0] C_BU = qc(1.772);

    function automatic signed [XW-1:0] fx(input signed [DW-1:0] a, input signed [CW-1:0] c);
        reg signed [PW-1:0] p;
        begin
            p  = PW'(a) * PW'(c) + (PW'(1) <<< (CFRAC - 1));
            p  = p >>> CFRAC;
            fx = XW'(p);
        end
    endfunction

    // stage 1: products / RCT
    reg               s1_v;
    reg signed [XW-1:0] s1_x0, s1_x1, s1_x2;
    // stage 2 is the output register

    wire adv1 = !s1_v || !out_valid || out_ready;   // stage 1 can take a new pixel
    wire adv2 = !out_valid || out_ready;            // output register can be loaded
    assign in_ready = adv1 && !rst;

    wire signed [DW-1:0] y  = in_s[0*DW +: DW];
    wire signed [DW-1:0] cb = in_s[1*DW +: DW];
    wire signed [DW-1:0] cr = in_s[2*DW +: DW];
    wire signed [XW-1:0] ye = XW'(y), cbe = XW'(cb), cre = XW'(cr);
    wire signed [XW-1:0] g53 = ye - ((cbe + cre) >>> 2);

    wire do_mct = cfg_mct && (cfg_ncomp == 2'd3);

    function automatic [15:0] finish(input signed [XW-1:0] x, input [4:0] prec, input sgn,
                                     input rev);
        reg signed [XW-1:0] v, lo, hi;
        begin
            v = x;
            if (!rev) v = (v + (XW'(1) <<< (FRAC - 1))) >>> FRAC;
            if (!sgn) begin
                v  = v + (XW'(1) <<< (prec - 5'd1));
                lo = '0;
                hi = (XW'(1) <<< prec) - XW'(1);
            end else begin
                lo = -(XW'(1) <<< (prec - 5'd1));
                hi = (XW'(1) <<< (prec - 5'd1)) - XW'(1);
            end
            if (v < lo) v = lo;
            if (v > hi) v = hi;
            finish = v[15:0];
        end
    endfunction

    always @(posedge clk) begin
        if (rst) begin
            s1_v      <= 1'b0;
            s1_x0     <= '0; s1_x1 <= '0; s1_x2 <= '0;
            out_valid <= 1'b0;
            out_pix   <= '0;
        end else begin
            if (adv2) begin
                out_valid <= s1_v;
                if (s1_v) begin
                    out_pix[0*16 +: 16] <= finish(s1_x0, cfg_prec[0*5 +: 5], cfg_signed[0], cfg_rev);
                    out_pix[1*16 +: 16] <= finish(s1_x1, cfg_prec[1*5 +: 5], cfg_signed[1], cfg_rev);
                    out_pix[2*16 +: 16] <= finish(s1_x2, cfg_prec[2*5 +: 5], cfg_signed[2], cfg_rev);
                end
            end
            if (adv1) begin
                s1_v <= in_valid;
                if (in_valid) begin
                    if (!do_mct) begin
                        s1_x0 <= ye; s1_x1 <= cbe; s1_x2 <= cre;
                    end else if (cfg_rev) begin
                        s1_x0 <= cre + g53;
                        s1_x1 <= g53;
                        s1_x2 <= cbe + g53;
                    end else begin
                        s1_x0 <= ye + fx(cr, C_RV);
                        s1_x1 <= ye - fx(cb, C_GU) - fx(cr, C_GV);
                        s1_x2 <= ye + fx(cb, C_BU);
                    end
                end
            end
        end
    end
endmodule

`default_nettype wire
