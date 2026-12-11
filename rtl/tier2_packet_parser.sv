`default_nettype none

// Tier-2 decoder: packet headers and code-block data dispatch (T.800 Annex B).
//
// Input: coding parameters from codestream_parser and the concatenated tile
// body bytes. Output: one command per code-block, in packet order and, within a
// packet, subband by subband in raster order, followed by exactly cmd_nbytes
// body bytes on o_*. The command fields match t1_core's cmd_* inputs plus the
// block's position (component, resolution, subband index, code-block grid x/y).
//
// Every code-block of every packet is emitted, including blocks that are not
// included (npasses = 0, nbytes = 0): the downstream coef_writer then writes
// zeros, so the coefficient store never keeps data from an earlier frame.
//
// Profile (same as codestream_parser): one tile, one quality layer, one
// precinct per resolution, 32x32 code-blocks, no SOP/EPH. With one layer every
// code-block is coded at most once, so Lblock and the tag trees are per packet.
// Progressions LRCP/RLCP/RPCL reduce to resolution-major order, PCRL/CPRL to
// component-major order.
//
// Packet header decoding follows OpenJPEG: inclusion tag tree with threshold
// 1, zero bit-plane tag tree, number-of-passes codewords, Lblock increments,
// length bits = Lblock + floor(log2(passes)), bit unstuffing after 0xFF, and
// after the header one stuffed byte is skipped when the last header byte was
// 0xFF. The two tag trees live in RAM and are cleared at the start of each
// subband (only the nodes of that subband).
//
// numbps = guard + expn_b - zero_bitplanes (= Mb + 1 - zbp). numbps <= 0 for an
// included block sets err_range (sticky, review v1.0 4.2) and numbps = 1.
//
// err_code: 1 subband larger than MAXCB x MAXCB code-blocks or packet with more
// than MAX_DESC code-blocks, 2 tile data ended inside a packet, 3 zero bit-plane
// tag tree overflow, 4 code-block length >= 65536 bytes.
module tier2_packet_parser #(
    parameter integer MAXCB    = 64,     // max code-blocks per subband row/column
    parameter integer MAX_DESC = 8192    // max code-blocks per packet
) (
    input  wire              clk,
    input  wire              rst,

    input  wire              cfg_valid,
    input  wire [15:0]       cfg_width,
    input  wire [15:0]       cfg_height,
    input  wire [1:0]        cfg_ncomp,
    input  wire [2:0]        cfg_nl,
    input  wire [2:0]        cfg_prog,
    input  wire [2:0]        cfg_guard,
    input  wire [19*5-1:0]   cfg_expn,

    input  wire [7:0]        t_data,
    input  wire              t_valid,
    output wire              t_ready,
    input  wire              t_eoc,

    output reg               cmd_valid,
    input  wire              cmd_ready,
    output reg  [5:0]        cmd_w,
    output reg  [5:0]        cmd_h,
    output reg  [1:0]        cmd_orient,
    output reg  [4:0]        cmd_numbps,
    output reg  [7:0]        cmd_npasses,
    output reg  [15:0]       cmd_nbytes,
    output reg  [1:0]        cmd_comp,
    output reg  [2:0]        cmd_res,
    output reg  [4:0]        cmd_bidx,
    output reg  [6:0]        cmd_cbx,
    output reg  [6:0]        cmd_cby,

    output wire [7:0]        o_data,
    output wire              o_valid,
    input  wire              o_ready,

    output reg               done,
    output reg               error,
    output reg  [7:0]        err_code,
    output reg               err_range
);
    localparam integer LV  = $clog2(MAXCB) + 1;           // tag tree levels
    localparam integer TA  = $clog2((MAXCB * MAXCB * 4) / 3 + 1);
    localparam integer KW  = $clog2(MAX_DESC);
    localparam integer CBW = $clog2(MAXCB) + 1;           // code-block count width

    localparam [4:0] S_IDLE  = 5'd0;
    localparam [4:0] S_PKT   = 5'd1;
    localparam [4:0] S_PCHK  = 5'd2;
    localparam [4:0] S_PRES  = 5'd3;
    localparam [4:0] S_BSET  = 5'd4;
    localparam [4:0] S_LVL   = 5'd5;
    localparam [4:0] S_CLR   = 5'd6;
    localparam [4:0] S_BLK   = 5'd7;
    localparam [4:0] S_TTA   = 5'd8;
    localparam [4:0] S_TTR   = 5'd9;
    localparam [4:0] S_TTL   = 5'd10;
    localparam [4:0] S_TTW   = 5'd11;
    localparam [4:0] S_NP0   = 5'd12;
    localparam [4:0] S_NP1   = 5'd13;
    localparam [4:0] S_BITS  = 5'd14;
    localparam [4:0] S_LB    = 5'd15;
    localparam [4:0] S_STORE = 5'd16;
    localparam [4:0] S_NBLK  = 5'd17;
    localparam [4:0] S_ALIGN = 5'd18;
    localparam [4:0] S_EBSET = 5'd19;
    localparam [4:0] S_ERD   = 5'd20;
    localparam [4:0] S_ECMD  = 5'd21;
    localparam [4:0] S_FWD   = 5'd22;
    localparam [4:0] S_NEXT  = 5'd23;
    localparam [4:0] S_DRAIN = 5'd24;
    localparam [4:0] S_DONE  = 5'd25;
    localparam [4:0] S_ERR   = 5'd26;
    localparam [4:0] S_TTD   = 5'd27;

    // return points of the tag tree and multi-bit reads
    localparam [2:0] R_INC  = 3'd0;
    localparam [2:0] R_ZBP  = 3'd1;
    localparam [2:0] R_NP2  = 3'd2;
    localparam [2:0] R_NP5  = 3'd3;
    localparam [2:0] R_NP7  = 3'd4;
    localparam [2:0] R_LEN  = 3'd5;

    reg [4:0]  state;

    // packet loop
    reg [2:0]  p_r;
    reg [1:0]  p_c;
    reg        present;

    // the (up to) three subbands of the current packet
    reg [15:0] bw   [0:2];
    reg [15:0] bh   [0:2];
    reg [CBW-1:0] ncbx [0:2];
    reg [CBW-1:0] ncby [0:2];
    reg [1:0]  bi;            // current band slot
    reg [1:0]  nbnd;          // bands in packet (1 or 3)

    // code-block loop
    reg [CBW-1:0] cx, cy;
    reg [KW-1:0]  k;          // block index in packet (header pass)
    reg [KW-1:0]  ke;         // block index in packet (emit pass)

    // tag tree geometry of the current band
    reg [CBW-1:0] lw   [0:LV-1];
    reg [TA-1:0]  loff [0:LV-1];
    reg [CBW-1:0] gw, gh;     // level being set up
    reg [3:0]     nlev;
    reg [TA-1:0]  nnodes;
    reg [TA-1:0]  clr_i;

    // tag tree RAMs: {value[5:0], low[5:0]}
    reg [11:0] tt0 [0:(1<<TA)-1];
    reg [11:0] tt1 [0:(1<<TA)-1];
    reg [11:0] tt0_rd, tt1_rd;
    wire [11:0] tt_rd = tt_sel ? tt1_rd : tt0_rd;
    reg [TA-1:0] tt_a;
    reg        tt_sel;
    reg [5:0]  tt_thr;
    reg [3:0]  tt_lvl;
    reg [5:0]  tt_low;        // low carried down the tree
    reg [5:0]  cur_low, cur_val;
    reg [2:0]  ret;

    // per-block header fields
    reg        inc;
    reg [5:0]  zbp;
    reg [7:0]  np;
    reg [4:0]  lblock;
    reg [4:0]  rb_cnt;
    reg [23:0] rb_acc;

    // code-block descriptor RAM: {inc, zbp[5:0], npasses[7:0], length[15:0]}
    reg [30:0] desc [0:MAX_DESC-1];
    reg [30:0] desc_rd;

    // bit reader
    reg [7:0]  bbuf;
    reg [3:0]  bct;
    reg [15:0] fwd_cnt;

    integer i;

    // ---------------------------------------------------------------- geometry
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

    /* verilator lint_off UNUSEDSIGNAL */
    function automatic [2:0] flog2(input [7:0] n);
        begin
            if (n[7]) flog2 = 3'd7;
            else if (n[6]) flog2 = 3'd6;
            else if (n[5]) flog2 = 3'd5;
            else if (n[4]) flog2 = 3'd4;
            else if (n[3]) flog2 = 3'd3;
            else if (n[2]) flog2 = 3'd2;
            else if (n[1]) flog2 = 3'd1;
            else flog2 = 3'd0;
        end
    endfunction

    wire [2:0] nb_lvl = (p_r == 3'd0) ? cfg_nl : (cfg_nl - p_r + 3'd1);
    wire [15:0] d_ll_w = bdim(cfg_width,  nb_lvl, 1'b0);
    wire [15:0] d_ll_h = bdim(cfg_height, nb_lvl, 1'b0);
    wire [15:0] d_hi_w = bdim(cfg_width,  nb_lvl, 1'b1);
    wire [15:0] d_hi_h = bdim(cfg_height, nb_lvl, 1'b1);

    wire [1:0] orient = (p_r == 3'd0) ? 2'd0 : (bi + 2'd1);
    wire [4:0] bidx   = (p_r == 3'd0) ? 5'd0 : (5'd3 * {2'd0, p_r - 3'd1} + {3'd0, bi} + 5'd1);
    wire [4:0] expn_b = cfg_expn[bidx*5 +: 5];

    // code-block counts of the three band slots (valid in S_PCHK)
    wire [11:0] ccnt_x [0:2];
    wire [11:0] ccnt_y [0:2];
    genvar g;
    generate
        for (g = 0; g < 3; g = g + 1) begin : g_cnt
            assign ccnt_x[g] = 12'(({1'b0, bw[g]} + 17'd31) >> 5);
            assign ccnt_y[g] = 12'(({1'b0, bh[g]} + 17'd31) >> 5);
        end
    endgenerate
    wire [24:0] ccnt_tot = {13'd0, ccnt_x[0]} * {13'd0, ccnt_y[0]} +
                           {13'd0, ccnt_x[1]} * {13'd0, ccnt_y[1]} +
                           {13'd0, ccnt_x[2]} * {13'd0, ccnt_y[2]};
    /* verilator lint_off WIDTHEXPAND */
    wire too_big = (ccnt_x[0] > MAXCB) || (ccnt_y[0] > MAXCB) ||
                   (ccnt_x[1] > MAXCB) || (ccnt_y[1] > MAXCB) ||
                   (ccnt_x[2] > MAXCB) || (ccnt_y[2] > MAXCB) ||
                   (ccnt_tot > MAX_DESC);
    /* verilator lint_on WIDTHEXPAND */

    // ---------------------------------------------------------------- bit reader
    wire       need_fetch = (bct == 4'd0);
    wire [3:0] nct        = (bbuf == 8'hFF) ? 4'd7 : 4'd8;
    wire [7:0] cur_byte   = need_fetch ? t_data : bbuf;
    wire [3:0] cur_ct     = need_fetch ? nct : bct;
    wire       bit_ok     = !need_fetch || t_valid;
    wire [3:0] cur_bit    = cur_ct - 4'd1;
    /* verilator lint_on UNUSEDSIGNAL */
    wire       bit_val    = cur_byte[cur_bit[2:0]];

    wire tt_more  = (cur_low < tt_thr) && (cur_low < cur_val);
    wire want_bit = (state == S_PRES) || (state == S_NP0) || (state == S_NP1) ||
                    (state == S_BITS && rb_cnt != 5'd0) || (state == S_LB) ||
                    (state == S_TTL && tt_more);
    wire take     = want_bit && bit_ok;
    wire starved  = t_eoc && !t_valid;

    assign t_ready = (state == S_FWD)   ? o_ready :
                     (state == S_ALIGN) ? (bbuf == 8'hFF) :
                     (state == S_DRAIN) ? 1'b1 :
                     (want_bit && need_fetch);
    assign o_valid = (state == S_FWD) && t_valid;
    assign o_data  = t_data;

    // tag tree address of the current level
    wire [CBW-1:0] tx = cx >> tt_lvl;
    wire [CBW-1:0] ty = cy >> tt_lvl;
    wire [TA-1:0]  tt_addr = loff[tt_lvl[$clog2(LV)-1:0]] +
                             TA'(ty * lw[tt_lvl[$clog2(LV)-1:0]]) + TA'(tx);

    // emit-side numbps
    wire [7:0] numbps_s = {5'd0, cfg_guard} + {3'd0, expn_b} - {2'd0, desc_rd[29:24]};
    wire [15:0] bw_left = bw[bi] - 16'({cx, 5'd0});
    wire [15:0] bh_left = bh[bi] - 16'({cy, 5'd0});
    wire [5:0] bw_rem = (bw_left >= 16'd32) ? 6'd32 : bw_left[5:0];
    wire [5:0] bh_rem = (bh_left >= 16'd32) ? 6'd32 : bh_left[5:0];
    wire [7:0] numbps_nc = {5'd0, cfg_guard} + {3'd0, expn_b};

    /* verilator lint_off BLKSEQ */
    always @(posedge clk) begin
        if (state == S_CLR) begin
            tt0[clr_i] <= {6'd63, 6'd0};
            tt1[clr_i] <= {6'd63, 6'd0};
        end else if (state == S_TTW) begin
            if (tt_sel) tt1[tt_a] <= {cur_val, cur_low};
            else        tt0[tt_a] <= {cur_val, cur_low};
        end
        tt0_rd <= tt0[tt_a];
        tt1_rd <= tt1[tt_a];
        if (state == S_STORE)
            desc[k] <= {inc, zbp, np, rb_acc[15:0]};
        desc_rd <= desc[ke];
    end

    always @(posedge clk) begin
        if (rst) begin
            state      <= S_IDLE;
            p_r        <= 3'd0;
            p_c        <= 2'd0;
            present    <= 1'b0;
            bi         <= 2'd0;
            nbnd       <= 2'd0;
            cx         <= '0;
            cy         <= '0;
            k          <= '0;
            ke         <= '0;
            gw         <= '0;
            gh         <= '0;
            nlev       <= 4'd0;
            nnodes     <= '0;
            clr_i      <= '0;
            tt_a       <= '0;
            tt_sel     <= 1'b0;
            tt_thr     <= 6'd0;
            tt_lvl     <= 4'd0;
            tt_low     <= 6'd0;
            cur_low    <= 6'd0;
            cur_val    <= 6'd0;
            ret        <= R_INC;
            inc        <= 1'b0;
            zbp        <= 6'd0;
            np         <= 8'd0;
            lblock     <= 5'd3;
            rb_cnt     <= 5'd0;
            rb_acc     <= 24'd0;
            bbuf       <= 8'd0;
            bct        <= 4'd0;
            fwd_cnt    <= 16'd0;
            cmd_valid  <= 1'b0;
            cmd_w      <= 6'd0;
            cmd_h      <= 6'd0;
            cmd_orient <= 2'd0;
            cmd_numbps <= 5'd0;
            cmd_npasses<= 8'd0;
            cmd_nbytes <= 16'd0;
            cmd_comp   <= 2'd0;
            cmd_res    <= 3'd0;
            cmd_bidx   <= 5'd0;
            cmd_cbx    <= 7'd0;
            cmd_cby    <= 7'd0;
            done       <= 1'b0;
            error      <= 1'b0;
            err_code   <= 8'd0;
            err_range  <= 1'b0;
            for (i = 0; i < 3; i = i + 1) begin
                bw[i] <= 16'd0; bh[i] <= 16'd0; ncbx[i] <= '0; ncby[i] <= '0;
            end
            for (i = 0; i < LV; i = i + 1) begin
                lw[i] <= '0; loff[i] <= '0;
            end
        end else begin
            if (take) begin
                if (need_fetch) begin
                    bbuf <= t_data;
                    bct  <= nct - 4'd1;
                end else begin
                    bct  <= bct - 4'd1;
                end
            end

            case (state)
            S_IDLE: if (cfg_valid) begin
                p_r   <= 3'd0;
                p_c   <= 2'd0;
                state <= S_PKT;
            end

            // ------------------------------------------------ packet setup
            S_PKT: begin
                if (p_r == 3'd0) begin
                    bw[0] <= d_ll_w; bh[0] <= d_ll_h;
                    bw[1] <= 16'd0;  bh[1] <= 16'd0;
                    bw[2] <= 16'd0;  bh[2] <= 16'd0;
                    nbnd  <= 2'd1;
                end else begin
                    bw[0] <= d_hi_w; bh[0] <= d_ll_h;   // HL
                    bw[1] <= d_ll_w; bh[1] <= d_hi_h;   // LH
                    bw[2] <= d_hi_w; bh[2] <= d_hi_h;   // HH
                    nbnd  <= 2'd3;
                end
                bbuf  <= 8'd0;
                bct   <= 4'd0;
                state <= S_PCHK;
            end
            S_PCHK: begin
                for (i = 0; i < 3; i = i + 1) begin
                    ncbx[i] <= CBW'(ccnt_x[i]);
                    ncby[i] <= CBW'(ccnt_y[i]);
                end
                if (too_big) begin
                    state    <= S_ERR;
                    error    <= 1'b1;
                    err_code <= 8'd1;
                end else if ((ccnt_x[0] == 12'd0 || ccnt_y[0] == 12'd0) &&
                             (ccnt_x[1] == 12'd0 || ccnt_y[1] == 12'd0) &&
                             (ccnt_x[2] == 12'd0 || ccnt_y[2] == 12'd0)) begin
                    state <= S_NEXT;               // empty precinct: no packet
                end else begin
                    state <= S_PRES;
                end
            end
            S_PRES: if (take) begin
                present <= bit_val;
                bi      <= 2'd0;
                k       <= '0;
                state   <= bit_val ? S_BSET : S_ALIGN;
            end

            // ------------------------------------------------ band setup
            S_BSET: begin
                if (bi == nbnd) begin
                    state <= S_ALIGN;
                end else if (ncbx[bi] == '0 || ncby[bi] == '0) begin
                    bi <= bi + 2'd1;
                end else begin
                    gw      <= ncbx[bi];
                    gh      <= ncby[bi];
                    nlev    <= 4'd0;
                    nnodes  <= '0;
                    state   <= S_LVL;
                end
            end
            S_LVL: begin
                lw[nlev[$clog2(LV)-1:0]]   <= gw;
                loff[nlev[$clog2(LV)-1:0]] <= nnodes;
                nnodes <= nnodes + TA'(gw * gh);
                nlev   <= nlev + 4'd1;
                gw     <= (gw + 1'b1) >> 1;
                gh     <= (gh + 1'b1) >> 1;
                if (gw == 1 && gh == 1) begin
                    clr_i <= '0;
                    state <= S_CLR;
                end
            end
            S_CLR: begin
                clr_i <= clr_i + 1'b1;
                if (clr_i == nnodes - 1'b1) begin
                    cx    <= '0;
                    cy    <= '0;
                    state <= S_BLK;
                end
            end

            // ------------------------------------------------ code-block header
            S_BLK: begin
                // inclusion tag tree, threshold = layer + 1 = 1
                lblock  <= 5'd3;
                tt_sel  <= 1'b0;
                tt_thr  <= 6'd1;
                tt_lvl  <= nlev - 4'd1;
                tt_low  <= 6'd0;
                ret     <= R_INC;
                state   <= S_TTA;
            end
            S_TTA: begin
                tt_a  <= tt_addr;
                state <= S_TTR;
            end
            S_TTR: state <= S_TTD;   // RAM read of tt_a in flight
            S_TTD: begin
                // node value and low (low carried from the parent level)
                cur_val <= tt_rd[11:6];
                cur_low <= (tt_low > tt_rd[5:0]) ? tt_low : tt_rd[5:0];
                state   <= S_TTL;
            end
            S_TTL: begin
                if (!tt_more) begin
                    state <= S_TTW;
                end else if (take) begin
                    if (bit_val) cur_val <= cur_low;
                    else         cur_low <= cur_low + 6'd1;
                end
            end
            S_TTW: begin
                tt_low <= cur_low;
                if (tt_lvl == 4'd0) begin
                    case (ret)
                    R_INC: begin
                        inc <= (cur_val == 6'd0);   // value < threshold 1
                        if (cur_val == 6'd0) begin
                            tt_sel <= 1'b1;
                            tt_thr <= 6'd63;
                            tt_lvl <= nlev - 4'd1;
                            tt_low <= 6'd0;
                            ret    <= R_ZBP;
                            state  <= S_TTA;
                        end else begin
                            zbp     <= 6'd0;
                            np      <= 8'd0;
                            rb_acc  <= 24'd0;
                            state   <= S_STORE;
                        end
                    end
                    default: begin   // R_ZBP
                        zbp <= cur_val;
                        if (cur_val >= 6'd63) begin
                            state    <= S_ERR;
                            error    <= 1'b1;
                            err_code <= 8'd3;
                        end else begin
                            state <= S_NP0;
                        end
                    end
                    endcase
                end else begin
                    tt_lvl <= tt_lvl - 4'd1;
                    state  <= S_TTA;
                end
            end
            S_NP0: if (take) begin
                if (!bit_val) begin np <= 8'd1; state <= S_LB; end
                else state <= S_NP1;
            end
            S_NP1: if (take) begin
                if (!bit_val) begin
                    np    <= 8'd2;
                    state <= S_LB;
                end else begin
                    rb_cnt <= 5'd2;
                    rb_acc <= 24'd0;
                    ret    <= R_NP2;
                    state  <= S_BITS;
                end
            end
            S_BITS: begin
                if (rb_cnt == 5'd0) begin
                    case (ret)
                    R_NP2: if (rb_acc[1:0] != 2'd3) begin
                        np <= 8'd3 + {6'd0, rb_acc[1:0]};
                        state <= S_LB;
                    end else begin
                        rb_cnt <= 5'd5; rb_acc <= 24'd0; ret <= R_NP5;
                    end
                    R_NP5: if (rb_acc[4:0] != 5'd31) begin
                        np <= 8'd6 + {3'd0, rb_acc[4:0]};
                        state <= S_LB;
                    end else begin
                        rb_cnt <= 5'd7; rb_acc <= 24'd0; ret <= R_NP7;
                    end
                    R_NP7: begin
                        np <= 8'd37 + {1'b0, rb_acc[6:0]};
                        state <= S_LB;
                    end
                    default: begin   // R_LEN
                        if (rb_acc[23:16] != 8'd0) begin
                            state    <= S_ERR;
                            error    <= 1'b1;
                            err_code <= 8'd4;
                        end else begin
                            state <= S_STORE;
                        end
                    end
                    endcase
                end else if (take) begin
                    rb_acc <= {rb_acc[22:0], bit_val};
                    rb_cnt <= rb_cnt - 5'd1;
                end
            end
            S_LB: if (take) begin
                if (bit_val) begin
                    lblock <= lblock + 5'd1;
                    if (lblock == 5'd24) begin       // length would not fit
                        state    <= S_ERR;
                        error    <= 1'b1;
                        err_code <= 8'd4;
                    end
                end else begin
                    if ({1'b0, lblock} + {3'd0, flog2(np)} > 6'd24) begin
                        state    <= S_ERR;
                        error    <= 1'b1;
                        err_code <= 8'd4;
                    end else begin
                        rb_cnt <= lblock + {2'd0, flog2(np)};
                        rb_acc <= 24'd0;
                        ret    <= R_LEN;
                        state  <= S_BITS;
                    end
                end
            end
            S_STORE: begin
                // desc[k] written by the RAM process
                k     <= k + 1'b1;
                state <= S_NBLK;
            end
            S_NBLK: begin
                if (cx == ncbx[bi] - 1'b1) begin
                    cx <= '0;
                    if (cy == ncby[bi] - 1'b1) begin
                        bi    <= bi + 2'd1;
                        state <= S_BSET;
                    end else begin
                        cy    <= cy + 1'b1;
                        state <= S_BLK;
                    end
                end else begin
                    cx    <= cx + 1'b1;
                    state <= S_BLK;
                end
            end

            // ------------------------------------------------ end of header
            S_ALIGN: begin
                if (bbuf != 8'hFF) begin
                    bct   <= 4'd0;
                    bi    <= 2'd0;
                    ke    <= '0;
                    state <= S_EBSET;
                end else if (t_valid) begin
                    bbuf  <= 8'd0;        // stuffed byte consumed (t_ready)
                end else if (starved) begin
                    state    <= S_ERR;
                    error    <= 1'b1;
                    err_code <= 8'd2;
                end
            end

            // ------------------------------------------------ dispatch
            S_EBSET: begin
                if (bi == nbnd) begin
                    state <= S_NEXT;
                end else if (ncbx[bi] == '0 || ncby[bi] == '0) begin
                    bi <= bi + 2'd1;
                end else begin
                    cx    <= '0;
                    cy    <= '0;
                    state <= S_ERD;
                end
            end
            S_ERD: begin
                // desc_rd <= desc[ke] issued this cycle
                state <= S_ECMD;
            end
            S_ECMD: begin
                if (!cmd_valid) begin
                    cmd_valid   <= 1'b1;
                    cmd_w       <= bw_rem;
                    cmd_h       <= bh_rem;
                    cmd_orient  <= orient;
                    cmd_comp    <= p_c;
                    cmd_res     <= p_r;
                    cmd_bidx    <= bidx;
                    cmd_cbx     <= 7'(cx);
                    cmd_cby     <= 7'(cy);
                    if (present && desc_rd[30]) begin
                        cmd_npasses <= desc_rd[23:16];
                        cmd_nbytes  <= desc_rd[15:0];
                        if (numbps_s[7] || numbps_s == 8'd0) begin
                            err_range  <= 1'b1;
                            cmd_numbps <= 5'd1;
                        end else begin
                            cmd_numbps <= (numbps_s > 8'd31) ? 5'd31 : numbps_s[4:0];
                        end
                    end else begin
                        cmd_npasses <= 8'd0;
                        cmd_nbytes  <= 16'd0;
                        cmd_numbps  <= (numbps_nc > 8'd31) ? 5'd31 : numbps_nc[4:0];
                    end
                end else if (cmd_ready) begin
                    cmd_valid <= 1'b0;
                    fwd_cnt   <= cmd_nbytes;
                    state     <= S_FWD;
                end
            end
            S_FWD: begin
                if (fwd_cnt == 16'd0) begin
                    ke <= ke + 1'b1;
                    if (cx == ncbx[bi] - 1'b1) begin
                        cx <= '0;
                        if (cy == ncby[bi] - 1'b1) begin
                            bi    <= bi + 2'd1;
                            state <= S_EBSET;
                        end else begin
                            cy    <= cy + 1'b1;
                            state <= S_ERD;
                        end
                    end else begin
                        cx    <= cx + 1'b1;
                        state <= S_ERD;
                    end
                end else if (t_valid && o_ready) begin
                    fwd_cnt <= fwd_cnt - 16'd1;
                end else if (starved) begin
                    state    <= S_ERR;
                    error    <= 1'b1;
                    err_code <= 8'd2;
                end
            end

            // ------------------------------------------------ next packet
            S_NEXT: begin
                state <= S_PKT;
                if (cfg_prog == 3'd3 || cfg_prog == 3'd4) begin
                    // component-major (PCRL, CPRL)
                    if (p_r == cfg_nl) begin
                        p_r <= 3'd0;
                        if (p_c == cfg_ncomp - 2'd1) state <= S_DRAIN;
                        else p_c <= p_c + 2'd1;
                    end else begin
                        p_r <= p_r + 3'd1;
                    end
                end else begin
                    // resolution-major (LRCP, RLCP, RPCL)
                    if (p_c == cfg_ncomp - 2'd1) begin
                        p_c <= 2'd0;
                        if (p_r == cfg_nl) state <= S_DRAIN;
                        else p_r <= p_r + 3'd1;
                    end else begin
                        p_c <= p_c + 2'd1;
                    end
                end
            end
            S_DRAIN: begin
                // bytes after the last packet are ignored
                if (starved) begin
                    done  <= 1'b1;
                    state <= S_DONE;
                end
            end
            default: ;   // S_DONE, S_ERR
            endcase

            // header ran out of data
            if (want_bit && need_fetch && starved) begin
                state    <= S_ERR;
                error    <= 1'b1;
                err_code <= 8'd2;
            end
        end
    end
    /* verilator lint_on BLKSEQ */
endmodule

`default_nettype wire
