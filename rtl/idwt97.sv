`default_nettype none

// Inverse discrete wavelet transform, 9/7 irreversible (fixed point) and 5/3
// reversible (integer), for one component held in a Mallat-layout buffer.
//
// Memory: Avalon-MM style master, one DW-bit sample per word, word address
// = cfg_base + y*cfg_stride + x. Reads may take any latency (readdatavalid,
// in order); waitrequest is honoured on reads and writes. The transform
// runs in place: for level = NL..1 it transforms the top-left w x h region
// (w = ceil(W/2^(level-1)), h likewise), first every row, then every column
// (T.800 2D_SR order, as OpenJPEG), with whole-sample symmetric extension.
//
// Numerics (bit-exact with tools/j2kref idwt53_1d / idwt97_1d):
//   5/3: x[2n]  -= (x[2n-1] + x[2n+1] + 2) >>> 2;  x[2n+1] += (x[2n] + x[2n+2]) >>> 1
//   9/7: even *= K, odd *= 1/K, then even -= d*(..), odd -= g*(..), even -= b*(..),
//        odd -= a*(..); every product is (p + 2^(CFRAC-1)) >>> CFRAC.
//   9/7 samples carry FRAC fractional bits (set by the dequantiser; this module
//   does not depend on it). A line of length 1 is passed through unchanged.
//
// Functional (v0) architecture: one line at a time in two half-line buffers,
// one lifting update per cycle. The review's streaming 2-samples/cycle
// idwt97_chain (vstage/hstage, line buffers) is the throughput target; see
// rtl/README.md.
module idwt97 #(
    parameter integer DW    = 27,
    parameter integer AW    = 32,
    parameter integer MAXN  = 4096,   // longest line (tile width/height)
    parameter integer CFRAC = 20
) (
    input  wire          clk,
    input  wire          rst,

    input  wire          start,
    input  wire [15:0]   cfg_width,
    input  wire [15:0]   cfg_height,
    input  wire [2:0]    cfg_nl,
    input  wire          cfg_rev,      // 1 = 5/3 reversible, 0 = 9/7
    input  wire [AW-1:0] cfg_base,
    input  wire [AW-1:0] cfg_stride,
    output wire          busy,
    output reg           done,

    output reg  [AW-1:0] mem_address,
    output reg           mem_read,
    output reg           mem_write,
    output reg  [DW-1:0] mem_writedata,
    input  wire          mem_waitrequest,
    input  wire [DW-1:0] mem_readdata,
    input  wire          mem_readdatavalid
);
    localparam integer HW = $clog2(MAXN / 2 + 1);   // half-line index width
    localparam integer NW = $clog2(MAXN + 1);       // line index width
    localparam integer CW = CFRAC + 3;
    // round(c * 2^20); regenerate from j2kref.py if CFRAC changes
    localparam signed [CW-1:0] C_ALPHA = -23'sd1663182;
    localparam signed [CW-1:0] C_BETA  = -23'sd55554;
    localparam signed [CW-1:0] C_GAMMA =  23'sd925799;
    localparam signed [CW-1:0] C_DELTA =  23'sd465051;
    localparam signed [CW-1:0] C_K     =  23'sd1289931;
    localparam signed [CW-1:0] C_INVK  =  23'sd852380;

    localparam [3:0] S_IDLE  = 4'd0;
    localparam [3:0] S_LEVEL = 4'd1;
    localparam [3:0] S_LINE  = 4'd2;
    localparam [3:0] S_LOAD  = 4'd3;
    localparam [3:0] S_LIFT  = 4'd4;
    localparam [3:0] S_STORE = 4'd5;
    localparam [3:0] S_NEXT  = 4'd6;

    // Lifting step codes
    localparam [2:0] L_SCALE = 3'd0;
    localparam [2:0] L_E53   = 3'd1;
    localparam [2:0] L_O53   = 3'd2;
    localparam [2:0] L_E97   = 3'd3;
    localparam [2:0] L_O97   = 3'd4;

    reg [3:0]    state;
    reg [2:0]    lev;
    reg [15:0]   lw, lh;          // region size at this level
    reg          cols;            // 0: row phase, 1: column phase
    reg [15:0]   line;
    reg [NW-1:0] n;
    reg [HW-1:0] ne, no;          // even (low) and odd (high) counts
    reg [AW-1:0] lbase, lstep;
    reg [NW-1:0] rd_i, rv_i, wr_i;
    reg [AW-1:0] rd_addr, wr_addr;
    reg [2:0]    step_idx;        // position in the lifting program
    reg [HW-1:0] k;

    reg signed [DW-1:0] ev [0:MAXN/2];
    reg signed [DW-1:0] od [0:MAXN/2];

    assign busy = (state != S_IDLE);

    // ceil(v / 2^s)
    /* verilator lint_off BLKSEQ */
    /* verilator lint_off UNUSEDSIGNAL */
    function [15:0] cdiv(input [15:0] v, input [2:0] s);
        reg [16:0] t;
        begin
            t = ({1'b0, v} + (17'd1 << s) - 17'd1) >> s;
            cdiv = t[15:0];
        end
    endfunction

    function signed [DW-1:0] fxmul(input signed [DW:0] a, input signed [CW-1:0] c);
        reg signed [DW+CW:0] p;
        begin
            p = a * c + $signed({{(DW+CW){1'b0}}, 1'b1} << (CFRAC - 1));
            p = p >>> CFRAC;
            fxmul = p[DW-1:0];
        end
    endfunction
    /* verilator lint_on BLKSEQ */

    // Lifting program: 5/3 = E53, O53; 9/7 = SCALE, E(delta), O(gamma), E(beta), O(alpha)
    wire [2:0] prog_len = cfg_rev ? 3'd2 : 3'd5;
    reg  [2:0] cur_step;
    reg  signed [CW-1:0] cur_c;
    always @(*) begin
        cur_c = C_DELTA;
        if (cfg_rev) cur_step = (step_idx == 3'd0) ? L_E53 : L_O53;
        else begin
            case (step_idx)
                3'd0: cur_step = L_SCALE;
                3'd1: begin cur_step = L_E97; cur_c = C_DELTA; end
                3'd2: begin cur_step = L_O97; cur_c = C_GAMMA; end
                3'd3: begin cur_step = L_E97; cur_c = C_BETA; end
                default: begin cur_step = L_O97; cur_c = C_ALPHA; end
            endcase
        end
    end

    // Neighbours for the current k (symmetric extension).
    wire [HW-1:0] km1 = (k == {HW{1'b0}}) ? {HW{1'b0}} : k - 1'b1;
    wire          e_has_r = ({1'b0, k, 1'b1} < {1'b0, n});            // 2k+1 < n
    wire          o_has_r = ({1'b0, k, 1'b0} + 2 < {1'b0, n});        // 2k+2 < n
    wire signed [DW-1:0] e_left  = od[km1];
    wire signed [DW-1:0] e_right = e_has_r ? od[k] : od[km1];
    wire signed [DW-1:0] o_left  = ev[k];
    wire signed [DW-1:0] o_right = o_has_r ? ev[k + 1'b1] : ev[k];
    wire signed [DW:0]   e_sum = {e_left[DW-1], e_left} + {e_right[DW-1], e_right};
    wire signed [DW:0]   o_sum = {o_left[DW-1], o_left} + {o_right[DW-1], o_right};
    wire signed [DW:0]   e53 = (e_sum + 2) >>> 2;
    wire signed [DW:0]   o53 = o_sum >>> 1;
    wire [HW-1:0] step_len = (cur_step == L_SCALE) ? ((ne > no) ? ne : no) :
                             (cur_step == L_E53 || cur_step == L_E97) ? ne : no;

    wire [NW-1:0] rv_odd_i = rv_i - {{(NW-HW){1'b0}}, ne};
    /* verilator lint_on UNUSEDSIGNAL */

    always @(posedge clk) begin
        if (rst) begin
            state <= S_IDLE;
            done <= 1'b0;
            mem_read <= 1'b0;
            mem_write <= 1'b0;
            mem_address <= {AW{1'b0}};
            mem_writedata <= {DW{1'b0}};
            lev <= 3'd0; lw <= 16'd0; lh <= 16'd0; cols <= 1'b0; line <= 16'd0;
            n <= {NW{1'b0}}; ne <= {HW{1'b0}}; no <= {HW{1'b0}};
            lbase <= {AW{1'b0}}; lstep <= {AW{1'b0}};
            rd_i <= {NW{1'b0}}; rv_i <= {NW{1'b0}}; wr_i <= {NW{1'b0}};
            rd_addr <= {AW{1'b0}}; wr_addr <= {AW{1'b0}};
            step_idx <= 3'd0; k <= {HW{1'b0}};
        end else begin
            done <= 1'b0;
            case (state)
                S_IDLE: if (start) begin
                    lev <= cfg_nl;
                    state <= (cfg_nl == 3'd0) ? S_IDLE : S_LEVEL;
                    if (cfg_nl == 3'd0) done <= 1'b1;
                end
                S_LEVEL: begin
                    lw <= cdiv(cfg_width, lev - 3'd1);
                    lh <= cdiv(cfg_height, lev - 3'd1);
                    cols <= 1'b0;
                    line <= 16'd0;
                    state <= S_LINE;
                end
                S_LINE: begin
                    if (!cols) begin
                        n <= lw[NW-1:0];
                        ne <= (lw[HW:1] + {{(HW-1){1'b0}}, lw[0]});
                        no <= lw[HW:1];
                        lbase <= cfg_base + {{(AW-16){1'b0}}, line} * cfg_stride;
                        lstep <= {{(AW-1){1'b0}}, 1'b1};
                        rd_addr <= cfg_base + {{(AW-16){1'b0}}, line} * cfg_stride;
                    end else begin
                        n <= lh[NW-1:0];
                        ne <= (lh[HW:1] + {{(HW-1){1'b0}}, lh[0]});
                        no <= lh[HW:1];
                        lbase <= cfg_base + {{(AW-16){1'b0}}, line};
                        lstep <= cfg_stride;
                        rd_addr <= cfg_base + {{(AW-16){1'b0}}, line};
                    end
                    rd_i <= {NW{1'b0}};
                    rv_i <= {NW{1'b0}};
                    state <= ((cols ? lh : lw) <= 16'd1) ? S_NEXT : S_LOAD;
                end
                S_LOAD: begin
                    // issue reads
                    if (mem_read && !mem_waitrequest) mem_read <= 1'b0;
                    if ((!mem_read || !mem_waitrequest) && (rd_i < n)) begin
                        mem_read <= 1'b1;
                        mem_address <= rd_addr;
                        rd_addr <= rd_addr + lstep;
                        rd_i <= rd_i + 1'b1;
                    end
                    // collect data (deinterleave: first ne samples low, rest high)
                    if (mem_readdatavalid) begin
                        if (rv_i < {{(NW-HW){1'b0}}, ne}) ev[rv_i[HW-1:0]] <= mem_readdata;
                        else od[rv_odd_i[HW-1:0]] <= mem_readdata;
                        rv_i <= rv_i + 1'b1;
                        if (rv_i + 1'b1 == n) begin
                            state <= S_LIFT;
                            step_idx <= 3'd0;
                            k <= {HW{1'b0}};
                        end
                    end
                end
                S_LIFT: begin
                    case (cur_step)
                        L_SCALE: begin
                            if (k < ne) ev[k] <= fxmul({ev[k][DW-1], ev[k]}, C_K);
                            if (k < no) od[k] <= fxmul({od[k][DW-1], od[k]}, C_INVK);
                        end
                        L_E53: ev[k] <= ev[k] - e53[DW-1:0];
                        L_O53: od[k] <= od[k] + o53[DW-1:0];
                        L_E97: ev[k] <= ev[k] - fxmul(e_sum, cur_c);
                        default: od[k] <= od[k] - fxmul(o_sum, cur_c);
                    endcase
                    if (k + 1'b1 >= step_len) begin
                        k <= {HW{1'b0}};
                        if (step_idx + 3'd1 == prog_len) begin
                            state <= S_STORE;
                            wr_i <= {NW{1'b0}};
                            wr_addr <= lbase;
                        end else begin
                            step_idx <= step_idx + 3'd1;
                        end
                    end else begin
                        k <= k + 1'b1;
                    end
                end
                S_STORE: begin
                    if (mem_write && !mem_waitrequest) mem_write <= 1'b0;
                    if ((!mem_write || !mem_waitrequest) && wr_i < n) begin
                        mem_write <= 1'b1;
                        mem_address <= wr_addr;
                        mem_writedata <= wr_i[0] ? od[wr_i[HW:1]] : ev[wr_i[HW:1]];
                        wr_addr <= wr_addr + lstep;
                        wr_i <= wr_i + 1'b1;
                    end
                    if (wr_i == n && (!mem_write || !mem_waitrequest)) begin
                        mem_write <= 1'b0;
                        state <= S_NEXT;
                    end
                end
                S_NEXT: begin
                    if (line + 16'd1 < (cols ? lw : lh)) begin
                        line <= line + 16'd1;
                        state <= S_LINE;
                    end else if (!cols) begin
                        cols <= 1'b1;
                        line <= 16'd0;
                        state <= S_LINE;
                    end else if (lev == 3'd1) begin
                        done <= 1'b1;
                        state <= S_IDLE;
                    end else begin
                        lev <= lev - 3'd1;
                        state <= S_LEVEL;
                    end
                end
                default: state <= S_IDLE;
            endcase
        end
    end
endmodule

`default_nettype wire
