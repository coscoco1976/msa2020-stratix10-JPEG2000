`default_nettype none

// Writes decoded code-block coefficients to the DDR coefficient store.
//
// Input: the raster coefficient stream of t1_core (sign + magnitude in half
// units) plus the block's component, subband index, and code-block grid position.
// Output: Avalon-MM write master, one AVW-bit word per code-block row segment.
//
// Layout (same as tools/j2kref coef_layout): a word holds LPW = AVW/COEF_W
// coefficients of one code-block row; a 32-wide row takes WPR = 32/LPW words.
// Subband b of component c starts at cfg_base[c][b] (word address) and has
// cfg_rwords[c][b] = ncbx*WPR words per coefficient row, so
//   address = base + (32*cby + y) * rwords + cbx*WPR + x/LPW.
// Unused lanes of a partial word (block narrower than the word) are not written
// (byteenable low).
//
// Coefficients are stored as COEF_W-bit two's complement half-unit values.
// A magnitude that does not fit saturates and sets err_ovf (sticky; review
// v1.0 4.2: the host retries in wide-storage mode, COEF_W=32).
module coef_writer #(
    parameter integer COEF_W = 16,
    parameter integer MAGW   = 20,
    parameter integer AVW    = 512,
    parameter integer AW     = 32,
    parameter integer NCOMP  = 3,
    parameter integer NBAND  = 19
) (
    input  wire                        clk,
    input  wire                        rst,

    input  wire [NCOMP*NBAND*AW-1:0]   cfg_base,
    input  wire [NCOMP*NBAND*16-1:0]   cfg_rwords,

    input  wire                        in_valid,
    output wire                        in_ready,
    input  wire                        in_neg,
    input  wire [MAGW-1:0]             in_mag,
    input  wire [4:0]                  in_x,
    input  wire [4:0]                  in_y,
    input  wire                        in_eol,
    input  wire                        in_last,
    input  wire [1:0]                  in_comp,
    input  wire [4:0]                  in_bidx,
    input  wire [6:0]                  in_cbx,
    input  wire [6:0]                  in_cby,

    output reg  [AW-1:0]               avm_address,
    output reg                         avm_write,
    output reg  [AVW-1:0]              avm_writedata,
    output reg  [AVW/8-1:0]            avm_byteenable,
    output wire [3:0]                  avm_burstcount,
    input  wire                        avm_waitrequest,

    output reg                         blk_done,
    output reg                         err_ovf,
    input  wire                        err_clr
);
    localparam integer LPW = AVW / COEF_W;        // coefficients per word
    localparam integer WPR = 32 / LPW;            // words per 32-wide row
    localparam integer LS  = $clog2(LPW);
    localparam integer BPL = COEF_W / 8;          // bytes per lane

    assign avm_burstcount = 4'd1;

    reg [AVW-1:0]   acc;
    reg [AVW/8-1:0] acc_be;
    reg             out_last;

    // Output register is free now or frees this cycle.
    wire out_free = !avm_write || !avm_waitrequest;
    assign in_ready = out_free;

    // Saturating conversion to COEF_W-bit two's complement.
    localparam integer XW = (MAGW > COEF_W) ? MAGW : COEF_W;
    localparam [XW-1:0] MAXV = {{(XW-COEF_W+1){1'b0}}, {(COEF_W-1){1'b1}}};
    wire [XW-1:0]       magx = {{(XW-MAGW){1'b0}}, in_mag};
    /* verilator lint_off CMPCONST */
    wire                ovf  = (magx > MAXV);   // constant 0 when COEF_W > MAGW
    /* verilator lint_on CMPCONST */
    wire [XW-1:0]       mags = ovf ? MAXV : magx;
    wire [COEF_W-1:0]   magc = mags[COEF_W-1:0];
    wire [COEF_W-1:0]   val  = in_neg ? (~magc + 1'b1) : magc;
    wire unused_mags = ^mags;

    // Address of the word holding the current coefficient.
    wire [6:0]  sel   = {5'd0, in_comp} * NBAND[6:0] + {2'd0, in_bidx};
    wire [AW-1:0] base   = cfg_base[sel*AW +: AW];
    wire [15:0]   rwords = cfg_rwords[sel*16 +: 16];
    wire [11:0]   row    = {in_cby, 5'd0} + {7'd0, in_y};
    wire [AW-1:0] addr   = base + row * rwords + in_cbx * WPR + ({27'd0, in_x} >> LS);

    wire [LS-1:0] lane = in_x[LS-1:0];
    wire word_end = ({{(32-LS){1'b0}}, lane} == LPW - 1) || in_eol;

    integer j;
    always @(posedge clk) begin
        if (rst) begin
            acc <= {AVW{1'b0}};
            acc_be <= {(AVW/8){1'b0}};
            avm_address <= {AW{1'b0}};
            avm_write <= 1'b0;
            avm_writedata <= {AVW{1'b0}};
            avm_byteenable <= {(AVW/8){1'b0}};
            out_last <= 1'b0;
            blk_done <= 1'b0;
            err_ovf <= 1'b0;
        end else begin
            blk_done <= 1'b0;
            if (err_clr) err_ovf <= 1'b0;
            if (avm_write && !avm_waitrequest) begin
                avm_write <= 1'b0;
                if (out_last) blk_done <= 1'b1;
            end
            if (in_valid && in_ready) begin
                if (ovf) err_ovf <= 1'b1;
                if (word_end) begin
                    avm_write <= 1'b1;
                    avm_address <= addr;
                    out_last <= in_last;
                    for (j = 0; j < LPW; j = j + 1) begin
                        if (j == {{(32-LS){1'b0}}, lane}) begin
                            avm_writedata[j*COEF_W +: COEF_W] <= val;
                            avm_byteenable[j*BPL +: BPL] <= {BPL{1'b1}};
                        end else begin
                            avm_writedata[j*COEF_W +: COEF_W] <= acc[j*COEF_W +: COEF_W];
                            avm_byteenable[j*BPL +: BPL] <= acc_be[j*BPL +: BPL];
                        end
                    end
                    acc <= {AVW{1'b0}};
                    acc_be <= {(AVW/8){1'b0}};
                end else begin
                    acc[lane*COEF_W +: COEF_W] <= val;
                    acc_be[lane*BPL +: BPL] <= {BPL{1'b1}};
                end
            end
        end
    end
endmodule

`default_nettype wire
