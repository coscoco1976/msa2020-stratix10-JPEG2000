`default_nettype none

// Dequantiser: coefficient store -> Mallat-layout IDWT input, one component.
//
// Reads the half-unit coefficients that coef_writer stored (COEF_W-bit two's
// complement, LPW = AVW/COEF_W per AVW-bit word, layout of tools/j2kref
// coef_layout: subband b of component c starts at cfg_base[c][b] and has
// cfg_rwords[c][b] words per coefficient row, sample X of a row in word X/LPW,
// lane X%LPW) and writes one DW-bit sample per word to the buffer that idwt97
// transforms in place: address = cfg_obase + (y0 + y) * cfg_ostride + x0 + x,
// where (x0, y0) is the subband's Mallat position (HL right of the LL part of
// its level, LH below it, HH diagonal).
//
// Numerics (bit-exact with tools/j2kref decode_image / dequant_fixed):
//   5/3 (cfg_rev = 1): q = sign * (|v| >> 1)          (quantisation index)
//   9/7 (cfg_rev = 0): q = sign * round(|v| * (2048 + mant_b) * 2^sh),
//       sh = Rb - expn_b + FRAC - 12, Rb = precision + gain_b (gain 0 LL,
//       1 HL/LH, 2 HH); round = add 2^(-sh-1) to the magnitude, shift right
//       (half away from zero). The result carries FRAC fraction bits, the
//       format idwt97 expects. A magnitude that does not fit DW-1 bits
//       saturates and sets err_sat (sticky).
//
// Interfaces: Avalon-MM pipelined read master on the coefficient store (up to
// DEPTH reads in flight, any latency, waitrequest honoured) and an Avalon-MM
// write master on the sample buffer (waitrequest honoured). Throughput: one
// sample per cycle once the read pipeline is full (three-stage arithmetic
// pipeline: lane select, multiply, shift/round/saturate).
module dequant #(
    parameter integer COEF_W = 16,
    parameter integer AVW    = 512,
    parameter integer AW     = 32,
    parameter integer DW     = 27,
    parameter integer NCOMP  = 3,
    parameter integer FRAC   = 8,
    parameter integer DEPTH  = 8
) (
    input  wire                      clk,
    input  wire                      rst,

    input  wire                      start,
    input  wire [1:0]                cfg_comp,
    input  wire [15:0]               cfg_width,
    input  wire [15:0]               cfg_height,
    input  wire [2:0]                cfg_nl,
    input  wire                      cfg_rev,
    input  wire [NCOMP*5-1:0]        cfg_prec,
    input  wire [19*5-1:0]           cfg_expn,
    input  wire [19*11-1:0]          cfg_mant,
    input  wire [NCOMP*19*AW-1:0]    cfg_base,
    input  wire [NCOMP*19*16-1:0]    cfg_rwords,
    input  wire [AW-1:0]             cfg_obase,
    input  wire [AW-1:0]             cfg_ostride,
    output wire                      busy,
    output reg                       done,

    // coefficient store read master
    output reg  [AW-1:0]             rd_address,
    output reg                       rd_read,
    input  wire                      rd_waitrequest,
    input  wire [AVW-1:0]            rd_readdata,
    input  wire                      rd_readdatavalid,

    // sample buffer write master
    output reg  [AW-1:0]             wr_address,
    output reg                       wr_write,
    output reg  [DW-1:0]             wr_writedata,
    input  wire                      wr_waitrequest,

    output reg                       err_sat,
    input  wire                      err_clr
);
    localparam integer LPW = AVW / COEF_W;      // coefficients per word
    localparam integer LS  = $clog2(LPW);
    localparam integer DA  = $clog2(DEPTH);
    localparam integer PW  = COEF_W + 12;       // product width
    localparam signed [7:0] FOFS = 8'(FRAC - 12);

    localparam [2:0] S_IDLE = 3'd0;
    localparam [2:0] S_BAND = 3'd1;
    localparam [2:0] S_RUN  = 3'd2;
    localparam [2:0] S_NEXT = 3'd3;
    localparam [2:0] S_FIN  = 3'd4;

    reg [2:0]  state;
    reg [1:0]  comp;

    // band loop
    reg [2:0]  br;            // resolution of the band (0 = LL)
    reg [1:0]  bo;            // orient 0 LL, 1 HL, 2 LH, 3 HH
    reg [15:0] bw, bh;        // band size
    reg [15:0] bx0, by0;      // Mallat position
    reg [AW-1:0] bbase;
    reg [15:0] brw;           // words per coefficient row in the store
    reg [15:0] bnw;           // words that hold band samples per row
    reg [11:0] bmul;          // 2048 + mant (1 for 5/3)
    reg signed [7:0] bsh;     // shift (5/3: -1, truncating)

    // read issue side
    reg [15:0] iy, iw;
    reg        idone;
    reg [DA:0] inflight;      // reads accepted, data not yet returned

    // word FIFO
    reg [AVW-1:0] fifo [0:DEPTH-1];
    reg [DA-1:0]  f_wp, f_rp;
    reg [DA:0]    f_cnt;

    // consume side
    reg [15:0] cy, cw;
    reg [LS-1:0] lane;
    reg        cdone;

    // arithmetic pipeline (global stall while a write waits)
    reg              s1_v, s2_v;
    reg [COEF_W-1:0] s1_mag;
    reg              s1_neg, s2_neg;
    reg [11:0]       s1_mul;
    reg signed [7:0] s1_sh, s2_sh;
    reg              s1_rnd, s2_rnd;
    reg [AW-1:0]     s1_a, s2_a;
    reg [PW-1:0]     s2_p;

    wire stall = wr_write && wr_waitrequest;
    wire adv   = !stall;

    // ------------------------------------------------------------ band setup
    function automatic [15:0] bdim(input [15:0] n, input [2:0] nb, input odd);
        reg [17:0] full, half;
        begin
            full = 18'd1 << nb;
            half = full >> 1;
            if (!odd)
                bdim = 16'(({2'd0, n} + full - 18'd1) >> nb);
            else if ({2'd0, n} <= half)
                bdim = 16'd0;
            else
                bdim = 16'(({2'd0, n} - half + full - 18'd1) >> nb);
        end
    endfunction

    wire [2:0]  nb    = (br == 3'd0) ? cfg_nl : (cfg_nl - br + 3'd1);
    wire [15:0] ll_w  = bdim(cfg_width,  nb, 1'b0);
    wire [15:0] ll_h  = bdim(cfg_height, nb, 1'b0);
    wire [15:0] hi_w  = bdim(cfg_width,  nb, 1'b1);
    wire [15:0] hi_h  = bdim(cfg_height, nb, 1'b1);
    wire [4:0]  bidx  = (br == 3'd0) ? 5'd0 : (5'd3 * {2'd0, br - 3'd1} + {3'd0, bo});
    wire [4:0]  expn  = cfg_expn[bidx*5 +: 5];
    wire [10:0] mant  = cfg_mant[bidx*11 +: 11];
    wire [4:0]  prec  = cfg_prec[comp*5 +: 5];
    wire [31:0] cbi   = 32'(comp) * 32'd19 + 32'(bidx);
    wire [1:0]  gain  = (bo == 2'd0) ? 2'd0 : (bo == 2'd3) ? 2'd2 : 2'd1;
    wire signed [7:0] sh97 = $signed({3'd0, prec}) + $signed({6'd0, gain}) -
                             $signed({3'd0, expn}) + FOFS;
    wire [15:0] n_bw  = (bo[0]) ? hi_w : ll_w;
    wire [15:0] n_bh  = (bo[1]) ? hi_h : ll_h;
    wire [15:0] n_nw  = 16'(({1'b0, n_bw} + 17'(LPW - 1)) >> LS);

    wire [15:0] last_w = bnw - 16'd1;
    wire [15:0] last_y = bh - 16'd1;

    // ------------------------------------------------------------ read issue
    wire fifo_room = ({1'b0, inflight} + {1'b0, f_cnt}) < (DA+2)'(DEPTH);
    wire pop;

    // ------------------------------------------------------------ consume
    wire [AVW-1:0]    fword  = fifo[f_rp];
    wire [COEF_W-1:0] lane_v = fword[lane*COEF_W +: COEF_W];
    wire [15:0]       cx     = {cw[15-LS:0], lane};       // sample x in the band
    wire              lane_last = (lane == LS'(LPW - 1)) || (cx == bw - 16'd1);
    wire              c_go   = (state == S_RUN) && !cdone && (f_cnt != '0) && adv;
    assign pop = c_go && lane_last;

    // stage 3 arithmetic (combinational on stage 2)
    wire [63:0] p64   = {{(64-PW){1'b0}}, s2_p};
    wire [5:0]  rsh   = (s2_sh < 0) ? ((-s2_sh > 8'sd63) ? 6'd63 : 6'(-s2_sh)) : 6'd0;
    wire [5:0]  lsh   = (s2_sh > 0) ? 6'(s2_sh) : 6'd0;
    wire [63:0] rnd   = (s2_rnd && rsh != 6'd0) ? (64'd1 << (rsh - 6'd1)) : 64'd0;
    wire [63:0] mag64 = (s2_sh < 0) ? ((p64 + rnd) >> rsh) : (p64 << lsh);
    wire        sat   = (mag64 > 64'((64'd1 << (DW - 1)) - 64'd1));
    wire [DW-1:0] magd = sat ? DW'((64'd1 << (DW - 1)) - 64'd1) : mag64[DW-1:0];

    assign busy = (state != S_IDLE);

    always @(posedge clk) begin
        if (rd_readdatavalid)
            fifo[f_wp] <= rd_readdata;
    end

    always @(posedge clk) begin
        if (rst) begin
            state <= S_IDLE;
            comp  <= 2'd0;
            br    <= 3'd0;
            bo    <= 2'd0;
            bw    <= 16'd0; bh <= 16'd0; bx0 <= 16'd0; by0 <= 16'd0;
            bbase <= '0;
            brw   <= 16'd0; bnw <= 16'd0;
            bmul  <= 12'd0; bsh <= 8'sd0;
            iy    <= 16'd0; iw <= 16'd0; idone <= 1'b1;
            inflight <= '0;
            f_wp  <= '0; f_rp <= '0; f_cnt <= '0;
            cy    <= 16'd0; cw <= 16'd0; lane <= '0; cdone <= 1'b1;
            s1_v  <= 1'b0; s2_v <= 1'b0;
            s1_mag <= '0; s1_neg <= 1'b0; s2_neg <= 1'b0; s1_mul <= 12'd0;
            s1_sh <= 8'sd0; s2_sh <= 8'sd0; s1_rnd <= 1'b0; s2_rnd <= 1'b0;
            s1_a  <= '0; s2_a <= '0; s2_p <= '0;
            rd_address <= '0; rd_read <= 1'b0;
            wr_address <= '0; wr_write <= 1'b0; wr_writedata <= '0;
            done  <= 1'b0;
            err_sat <= 1'b0;
        end else begin
            done <= 1'b0;
            if (err_clr) err_sat <= 1'b0;

            // ---------------------------------------------------- read master
            if (rd_read && !rd_waitrequest) begin
                rd_read <= 1'b0;
                if (iw == last_w) begin
                    iw <= 16'd0;
                    if (iy == last_y) idone <= 1'b1;
                    else iy <= iy + 16'd1;
                end else begin
                    iw <= iw + 16'd1;
                end
            end
            if (!rd_read && !idone && fifo_room && state == S_RUN &&
                !(rd_read && !rd_waitrequest)) begin
                rd_read    <= 1'b1;
                rd_address <= bbase + AW'(iy) * AW'(brw) + AW'(iw);
            end
            // inflight: +1 on accept, -1 on return
            inflight <= inflight + (DA+1)'(rd_read && !rd_waitrequest)
                                 - (DA+1)'(rd_readdatavalid);
            if (rd_readdatavalid) f_wp <= f_wp + 1'b1;
            if (pop) f_rp <= f_rp + 1'b1;
            f_cnt <= f_cnt + (DA+1)'(rd_readdatavalid) - (DA+1)'(pop);

            // ---------------------------------------------------- pipeline
            if (adv) begin
                // stage 1: lane select
                s1_v <= c_go;
                if (c_go) begin
                    s1_neg <= lane_v[COEF_W-1];
                    s1_mag <= lane_v[COEF_W-1] ? (~lane_v + 1'b1) : lane_v;
                    s1_mul <= bmul;
                    s1_sh  <= bsh;
                    s1_rnd <= !cfg_rev;
                    s1_a   <= cfg_obase + (AW'(by0) + AW'(cy)) * cfg_ostride + AW'(bx0) + AW'(cx);
                end
                // stage 2: multiply
                s2_v   <= s1_v;
                s2_p   <= PW'(s1_mag) * PW'(s1_mul);
                s2_neg <= s1_neg;
                s2_sh  <= s1_sh;
                s2_rnd <= s1_rnd;
                s2_a   <= s1_a;
                // stage 3: shift, round, saturate, write
                wr_write <= s2_v;
                if (s2_v) begin
                    wr_address   <= s2_a;
                    wr_writedata <= s2_neg ? (~magd + 1'b1) : magd;
                    if (sat) err_sat <= 1'b1;
                end
            end

            // consume counters
            if (c_go) begin
                if (lane_last) begin
                    lane <= '0;
                    if (cw == last_w) begin
                        cw <= 16'd0;
                        if (cy == last_y) cdone <= 1'b1;
                        else cy <= cy + 16'd1;
                    end else begin
                        cw <= cw + 16'd1;
                    end
                end else begin
                    lane <= lane + 1'b1;
                end
            end

            // ---------------------------------------------------- band loop
            case (state)
            S_IDLE: if (start) begin
                comp  <= cfg_comp;
                br    <= 3'd0;
                bo    <= 2'd0;
                state <= S_BAND;
            end
            S_BAND: begin
                bw    <= n_bw;
                bh    <= n_bh;
                bx0   <= bo[0] ? ll_w : 16'd0;
                by0   <= bo[1] ? ll_h : 16'd0;
                bbase <= cfg_base[cbi * AW +: AW];
                brw   <= cfg_rwords[cbi * 16 +: 16];
                bnw   <= n_nw;
                bmul  <= cfg_rev ? 12'd1 : (12'd2048 + {1'b0, mant});
                bsh   <= cfg_rev ? -8'sd1 : sh97;
                iy    <= 16'd0; iw <= 16'd0;
                cy    <= 16'd0; cw <= 16'd0; lane <= '0;
                if (n_bw == 16'd0 || n_bh == 16'd0) begin
                    state <= S_NEXT;               // empty band
                end else begin
                    idone <= 1'b0;
                    cdone <= 1'b0;
                    state <= S_RUN;
                end
            end
            S_RUN: if (idone && cdone) state <= S_NEXT;
            S_NEXT: begin
                state <= S_BAND;
                if (br == 3'd0) begin
                    if (cfg_nl == 3'd0) state <= S_FIN;
                    else begin br <= 3'd1; bo <= 2'd1; end
                end else if (bo == 2'd3) begin
                    if (br == cfg_nl) state <= S_FIN;
                    else begin br <= br + 3'd1; bo <= 2'd1; end
                end else begin
                    bo <= bo + 2'd1;
                end
            end
            S_FIN: begin
                // drain the arithmetic pipeline and the last write
                if (!s1_v && !s2_v && !wr_write) begin
                    done  <= 1'b1;
                    state <= S_IDLE;
                end
            end
            default: state <= S_IDLE;
            endcase
        end
    end
endmodule

`default_nettype wire
