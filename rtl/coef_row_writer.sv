`default_nettype none

// Writes decoded code-block rows to the DDR coefficient store.
//
// Input: one code-block row per beat from t1_cluster (32 lanes, sign +
// magnitude in half units, block width, row, component, subband index and
// code-block grid position). Rows of different code-blocks may arrive
// interleaved in any order: every beat carries its own position.
// Output: Avalon-MM write master, WPR = 32/LPW words per row, one word per
// cycle; only the words that hold lanes below the block width are written.
//
// Layout and value format are those of coef_writer.sv and tools/j2kref
// coef_layout, so the memory image is identical:
//   address = base + (32*cby + y) * rwords + cbx*WPR + x/LPW
// lanes at or beyond the block width are not written (byteenable low);
// values are COEF_W-bit two's complement half units, saturated, with sticky
// err_ovf for the wide-storage retry (review v1.0 4.2).
//
// coef_writer.sv takes one coefficient per cycle and stays as the reference
// for this layout; this writer takes a whole row per cycle, which the Tier-1
// cluster needs (a 4K frame has 26.5 M coefficients).
module coef_row_writer #(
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
    input  wire [31:0]                 in_neg,
    input  wire [32*MAGW-1:0]          in_mag,
    input  wire [4:0]                  in_y,
    input  wire [5:0]                  in_w,
    input  wire                        in_last,     // last row of the block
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
    localparam integer WPR = 32 / LPW;            // words per 32-wide row (1 or 2)
    localparam integer BPL = COEF_W / 8;          // bytes per lane
    localparam integer RB  = 32 * BPL;            // bytes per row

    assign avm_burstcount = 4'd1;

    // second word of a row (WPR == 2) waiting for the output register
    reg             pend;
    reg [AVW-1:0]   pend_data;
    reg [AVW/8-1:0] pend_be;
    reg [AW-1:0]    pend_addr;
    reg             pend_last;
    reg             out_last;

    wire out_free = !avm_write || !avm_waitrequest;
    assign in_ready = out_free && !pend;

    // Saturating conversion of all 32 lanes.
    localparam integer XW = (MAGW > COEF_W) ? MAGW : COEF_W;
    localparam [XW-1:0] MAXV = {{(XW-COEF_W+1){1'b0}}, {(COEF_W-1){1'b1}}};
    reg [32*COEF_W-1:0] row_val;
    reg [RB-1:0]        row_be;
    reg                 row_ovf;
    reg [XW-1:0]        magx;
    reg [COEF_W-1:0]    magc;
    integer l;
    always @(*) begin
        row_ovf = 1'b0;
        for (l = 0; l < 32; l = l + 1) begin
            magx = {{(XW-MAGW){1'b0}}, in_mag[l*MAGW +: MAGW]};
            /* verilator lint_off CMPCONST */
            if (magx > MAXV) begin
            /* verilator lint_on CMPCONST */
                magx = MAXV;
                if (l < in_w) row_ovf = 1'b1;
            end
            magc = magx[COEF_W-1:0];
            row_val[l*COEF_W +: COEF_W] = in_neg[l] ? (~magc + 1'b1) : magc;
            row_be[l*BPL +: BPL] = (l < in_w) ? {BPL{1'b1}} : {BPL{1'b0}};
        end
    end

    // Address of the first word of the row.
    wire [6:0]    sel    = {5'd0, in_comp} * NBAND[6:0] + {2'd0, in_bidx};
    wire [AW-1:0] base   = cfg_base[sel*AW +: AW];
    wire [15:0]   rwords = cfg_rwords[sel*16 +: 16];
    wire [11:0]   row    = {in_cby, 5'd0} + {7'd0, in_y};
    wire [AW-1:0] addr   = base + row * rwords + in_cbx * WPR;
    wire          two    = (WPR == 2) && (in_w > LPW[5:0]);

    always @(posedge clk) begin
        if (rst) begin
            avm_address <= {AW{1'b0}};
            avm_write <= 1'b0;
            avm_writedata <= {AVW{1'b0}};
            avm_byteenable <= {(AVW/8){1'b0}};
            out_last <= 1'b0;
            pend <= 1'b0;
            pend_data <= {AVW{1'b0}};
            pend_be <= {(AVW/8){1'b0}};
            pend_addr <= {AW{1'b0}};
            pend_last <= 1'b0;
            blk_done <= 1'b0;
            err_ovf <= 1'b0;
        end else begin
            blk_done <= 1'b0;
            if (err_clr) err_ovf <= 1'b0;
            if (avm_write && !avm_waitrequest) begin
                avm_write <= 1'b0;
                if (out_last) blk_done <= 1'b1;
            end
            if (pend && out_free) begin
                avm_write <= 1'b1;
                avm_address <= pend_addr;
                avm_writedata <= pend_data;
                avm_byteenable <= pend_be;
                out_last <= pend_last;
                pend <= 1'b0;
            end else if (in_valid && in_ready) begin
                if (row_ovf) err_ovf <= 1'b1;
                avm_write <= 1'b1;
                avm_address <= addr;
                avm_writedata <= row_val[0 +: AVW];
                avm_byteenable <= row_be[0 +: AVW/8];
                out_last <= in_last && !two;
                if (two) begin
                    pend <= 1'b1;
                    pend_addr <= addr + 1'b1;
                    pend_data <= row_val[(WPR-1)*AVW +: AVW];
                    pend_be <= row_be[(WPR-1)*(AVW/8) +: AVW/8];
                    pend_last <= in_last;
                end
            end
        end
    end
endmodule

`default_nettype wire
