`default_nettype none

// Tier-1 cluster: NCORE t1_core instances behind a code-block dispatcher and a
// row merger.
//
//   tier2_packet_parser --cmd+bytes--> dispatcher --> core 0..NCORE-1 --> merger --> rows
//
// Input buffer: commands and body bytes from Tier-2 first go into a central
// command FIFO (2^IN_CMD_AW entries) and byte FIFO (2^IN_BYTE_AW bytes). Tier-2
// parses each packet header before it can forward the packet's code-blocks,
// and with default precincts a packet holds a whole subband of a resolution
// (thousands of blocks at 4K). Without the buffer the cores idle during the
// header parse and Tier-2 waits on the cores during the body; with it the two
// overlap and the frame time approaches max(Tier-2 time, Tier-1 time).
//
// Dispatcher: each code-block command (with its nbytes body bytes behind it)
// goes to one core. Every core has a command queue (CQ_DEPTH entries) and
// a byte FIFO (2^FIFO_AW bytes, one M20K for FIFO_AW = 11) so Tier-2 can move
// on while the core is still decoding. A core can take a block when its
// command queue has room and its byte FIFO has room for all of the block's
// bytes, or is empty (a block larger than the FIFO then streams in as the core
// consumes it). Idle cores are preferred, lowest index first; otherwise the
// lowest-index core that can take the block.
//
// Merger: round-robin over the cores, one code-block row per beat. Rows of
// different blocks interleave; each beat carries its block's tag, row and
// width, and coef_row_writer computes the address from those, so the memory
// image does not depend on the order (it is identical to NCORE = 1).
//
// Interfaces are those of t1_core (command + bytes in, rows out), so
// NCORE = 1 is a drop-in replacement for a single core.
module t1_cluster #(
    parameter integer NCORE     = 16,
    parameter integer MAGW      = 20,
    parameter integer TAGW      = 32,
    parameter integer MAX_BYTES = 4096,
    parameter integer FIFO_AW   = 11,
    parameter integer CQ_DEPTH  = 2,
    parameter integer IN_CMD_AW = 12,     // central command FIFO: 4096 blocks
    parameter integer IN_BYTE_AW = 16     // central byte FIFO: 64 KiB
) (
    input  wire              clk,
    input  wire              rst,

    input  wire              cmd_valid,
    output wire              cmd_ready,
    input  wire [5:0]        cmd_w,
    input  wire [5:0]        cmd_h,
    input  wire [1:0]        cmd_orient,
    input  wire [4:0]        cmd_numbps,
    input  wire [7:0]        cmd_npasses,
    input  wire [15:0]       cmd_nbytes,
    input  wire [TAGW-1:0]   cmd_tag,

    input  wire [7:0]        s_data,
    input  wire              s_valid,
    output wire              s_ready,

    output reg               out_valid,
    input  wire              out_ready,
    output reg  [31:0]       out_neg,
    output reg  [32*MAGW-1:0] out_mag,
    output reg  [4:0]        out_y,
    output reg  [5:0]        out_w,
    output reg               out_last,
    output reg  [TAGW-1:0]   out_tag,

    output wire              err_t1,
    input  wire              err_clr,
    output wire              busy,
    output wire [NCORE-1:0]  core_busy       // for throughput statistics
);
    localparam integer CW   = (NCORE > 1) ? $clog2(NCORE) : 1;
    localparam integer CMDW = 6 + 6 + 2 + 5 + 8 + 16 + TAGW;
    localparam integer QW   = $clog2(CQ_DEPTH + 1);

    // ------------------------------------------------------------------
    // Central input buffer
    // ------------------------------------------------------------------
    wire [CMDW-1:0] ic_q;
    wire            ic_v, ic_full;
    wire [7:0]      ib_q;
    wire            ib_v, ib_full;
    reg             ic_pop, ib_pop;
    wire            ic_ne, ib_ne;
    wire [IN_CMD_AW:0]  ic_free;
    wire [IN_BYTE_AW:0] ib_free;
    wire            unused_in = ic_ne | ib_ne | (|ic_free) | (|ib_free);

    // Body bytes are accepted only for the command just taken (in_left), the
    // same contract as t1_core, whose decoder pulls exactly nbytes bytes.
    reg  [15:0] in_left;
    wire        ic_push = cmd_valid && cmd_ready;
    wire        ib_push = s_valid && s_ready;
    always @(posedge clk) begin
        if (rst)          in_left <= 16'd0;
        else if (ic_push) in_left <= cmd_nbytes;
        else if (ib_push) in_left <= in_left - 16'd1;
    end

    t1_fifo #(.W(CMDW), .AW(IN_CMD_AW)) u_icmd (
        .clk(clk), .rst(rst),
        .push(ic_push),
        .din({cmd_w, cmd_h, cmd_orient, cmd_numbps, cmd_npasses, cmd_nbytes, cmd_tag}),
        .full(ic_full), .free(ic_free),
        .pop(ic_pop), .dout(ic_q), .dvalid(ic_v), .nonempty(ic_ne)
    );
    t1_fifo #(.W(8), .AW(IN_BYTE_AW)) u_ibyte (
        .clk(clk), .rst(rst),
        .push(ib_push), .din(s_data),
        .full(ib_full), .free(ib_free),
        .pop(ib_pop), .dout(ib_q), .dvalid(ib_v), .nonempty(ib_ne)
    );
    assign cmd_ready = !ic_full && (in_left == 16'd0);
    assign s_ready   = !ib_full && (in_left != 16'd0);

    wire [CMDW-1:0] cmd_bus   = ic_q;
    wire [15:0]     hd_nbytes = ic_q[TAGW+15 -: 16];

    // ------------------------------------------------------------------
    // Per-core queues
    // ------------------------------------------------------------------
    reg  [NCORE-1:0]  cq_push;
    reg  [NCORE-1:0]  bf_push;
    wire [NCORE-1:0]  cq_can;       // core can take the pending block
    wire [NCORE-1:0]  cq_idle;      // core idle with nothing queued
    wire [NCORE-1:0]  c_cmd_ready, c_s_ready, c_out_valid, c_err, c_busy;
    wire [NCORE-1:0]  cq_nonempty, bf_nonempty;
    wire [NCORE-1:0]  c_room;       // room in the byte FIFO's RAM
    reg  [NCORE-1:0]  c_out_ready;

    wire [31:0]       c_out_neg  [0:NCORE-1];
    wire [32*MAGW-1:0] c_out_mag [0:NCORE-1];
    wire [4:0]        c_out_y    [0:NCORE-1];
    wire [5:0]        c_out_w    [0:NCORE-1];
    wire              c_out_last [0:NCORE-1];
    wire [TAGW-1:0]   c_out_tag  [0:NCORE-1];

    genvar gc;
    generate
        for (gc = 0; gc < NCORE; gc = gc + 1) begin : g_core
            // command queue
            reg  [CMDW-1:0] cq [0:CQ_DEPTH-1];
            reg  [QW-1:0]   cq_cnt;
            integer qi;
            wire            cq_pop = (cq_cnt != '0) && c_cmd_ready[gc];
            // write slot after this cycle's pop (shift register queue)
            wire [QW-1:0]   cq_wi  = cq_cnt - {{(QW-1){1'b0}}, cq_pop};
            always @(posedge clk) begin
                for (qi = 0; qi < CQ_DEPTH; qi = qi + 1) begin
                    if (cq_push[gc] && cq_wi == QW'(qi))
                        cq[qi] <= cmd_bus;
                    else if (cq_pop && qi < CQ_DEPTH - 1)
                        cq[qi] <= cq[qi + 1];
                end
            end
            always @(posedge clk) begin
                if (rst) cq_cnt <= '0;
                else     cq_cnt <= cq_cnt + {{(QW-1){1'b0}}, cq_push[gc]} - {{(QW-1){1'b0}}, cq_pop};
            end
            wire [CMDW-1:0] hd = cq[0];

            // byte FIFO
            wire [7:0]       bq;
            wire             bq_v, bf_full;
            wire [FIFO_AW:0] bf_free;
            t1_fifo #(.W(8), .AW(FIFO_AW)) u_bf (
                .clk(clk), .rst(rst),
                .push(bf_push[gc]), .din(ib_q), .full(bf_full), .free(bf_free),
                .pop(bq_v && c_s_ready[gc]), .dout(bq), .dvalid(bq_v), .nonempty(bf_nonempty[gc])
            );
            assign cq_nonempty[gc] = (cq_cnt != '0);
            assign cq_can[gc]  = (cq_cnt != CQ_DEPTH[QW-1:0]) &&
                                 (({1'b0, hd_nbytes} <= {{(16-FIFO_AW){1'b0}}, bf_free}) ||
                                  (!bf_nonempty[gc] && cq_cnt == '0));
            assign cq_idle[gc] = (cq_cnt == '0) && !c_busy[gc];
            assign c_room[gc]  = !bf_full;

            t1_core #(.MAGW(MAGW), .TAGW(TAGW), .MAX_BYTES(MAX_BYTES)) u_core (
                .clk(clk), .rst(rst),
                .cmd_valid(cq_cnt != '0), .cmd_ready(c_cmd_ready[gc]),
                .cmd_w(hd[CMDW-1 -: 6]), .cmd_h(hd[CMDW-7 -: 6]), .cmd_orient(hd[CMDW-13 -: 2]),
                .cmd_numbps(hd[CMDW-15 -: 5]), .cmd_npasses(hd[CMDW-20 -: 8]),
                .cmd_nbytes(hd[TAGW+15 -: 16]), .cmd_tag(hd[TAGW-1:0]),
                .s_data(bq), .s_valid(bq_v), .s_ready(c_s_ready[gc]),
                .out_valid(c_out_valid[gc]), .out_ready(c_out_ready[gc]),
                .out_neg(c_out_neg[gc]), .out_mag(c_out_mag[gc]), .out_y(c_out_y[gc]),
                .out_w(c_out_w[gc]), .out_last(c_out_last[gc]), .out_tag(c_out_tag[gc]),
                .err_t1(c_err[gc]), .err_clr(err_clr), .busy(c_busy[gc])
            );
        end
    endgenerate

    assign err_t1    = |c_err;
    assign core_busy = c_busy;

    // ------------------------------------------------------------------
    // Dispatcher
    // ------------------------------------------------------------------
    reg          fwd;           // forwarding the body bytes of a block
    reg [CW-1:0] fwd_core;
    reg [15:0]   fwd_left;

    // target: first idle core, else first core that can take the block
    reg          tgt_ok;
    reg [CW-1:0] tgt;
    integer t;
    always @(*) begin
        tgt_ok = 1'b0;
        tgt = '0;
        for (t = NCORE - 1; t >= 0; t = t - 1)
            if (cq_can[t]) begin tgt_ok = 1'b1; tgt = CW'(t); end
        for (t = NCORE - 1; t >= 0; t = t - 1)
            if (cq_can[t] && cq_idle[t]) begin tgt = CW'(t); end
    end

    wire   cmd_take = ic_v && !fwd && tgt_ok;

    integer f;
    always @(*) begin
        cq_push = '0;
        bf_push = '0;
        ic_pop  = cmd_take;
        ib_pop  = 1'b0;
        for (f = 0; f < NCORE; f = f + 1) begin
            if (cmd_take && tgt == CW'(f)) cq_push[f] = 1'b1;
            if (fwd && fwd_core == CW'(f) && c_room[f] && ib_v) begin
                ib_pop = 1'b1;
                bf_push[f] = 1'b1;
            end
        end
    end

    always @(posedge clk) begin
        if (rst) begin
            fwd <= 1'b0;
            fwd_core <= '0;
            fwd_left <= 16'd0;
        end else if (!fwd) begin
            if (cmd_take && hd_nbytes != 16'd0) begin
                fwd <= 1'b1;
                fwd_core <= tgt;
                fwd_left <= hd_nbytes;
            end
        end else if (ib_pop) begin
            fwd_left <= fwd_left - 16'd1;
            if (fwd_left == 16'd1) fwd <= 1'b0;
        end
    end

    // ------------------------------------------------------------------
    // Merger (round robin, one row per beat)
    // ------------------------------------------------------------------
    reg  [CW-1:0] rr;          // last granted core
    reg           g_ok;
    reg  [CW-1:0] g;
    integer m;
    /* verilator lint_off UNUSEDSIGNAL */
    integer idx;
    /* verilator lint_on UNUSEDSIGNAL */
    always @(*) begin
        g_ok = 1'b0;
        g = '0;
        for (m = NCORE; m >= 1; m = m - 1) begin
            idx = ({{(32-CW){1'b0}}, rr} + m) % NCORE;
            if (c_out_valid[idx]) begin g_ok = 1'b1; g = idx[CW-1:0]; end
        end
    end
    wire take = g_ok && (!out_valid || out_ready);
    integer r;
    always @(*) begin
        c_out_ready = '0;
        for (r = 0; r < NCORE; r = r + 1)
            if (take && g == CW'(r)) c_out_ready[r] = 1'b1;
    end

    always @(posedge clk) begin
        if (rst) begin
            rr <= CW'(NCORE - 1);
            out_valid <= 1'b0;
            out_neg <= 32'd0;
            out_mag <= {(32*MAGW){1'b0}};
            out_y <= 5'd0;
            out_w <= 6'd0;
            out_last <= 1'b0;
            out_tag <= {TAGW{1'b0}};
        end else begin
            if (out_valid && out_ready) out_valid <= 1'b0;
            if (take) begin
                rr <= g;
                out_valid <= 1'b1;
                out_neg <= c_out_neg[g];
                out_mag <= c_out_mag[g];
                out_y <= c_out_y[g];
                out_w <= c_out_w[g];
                out_last <= c_out_last[g];
                out_tag <= c_out_tag[g];
            end
        end
    end

    assign busy = ic_v || ib_v || fwd || (|c_busy) || (|cq_nonempty) || (|bf_nonempty) ||
                  (|c_out_valid) || out_valid;
endmodule

`default_nettype wire
