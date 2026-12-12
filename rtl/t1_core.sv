`default_nettype none

// Tier-1 code-block decoder: significance propagation, magnitude refinement
// and cleanup passes (ITU-T T.800 Annex D) on top of mq_decoder.
//
// Profile: code-block style 0 (no bypass, reset, termall, vertical-causal,
// segmentation symbols), code-blocks up to 32x32, one codeword segment.
//
// Output values use OpenJPEG's half units: with numbps = Mb + 1 - zero_bitplanes
// the first coded plane is numbps-1; a coefficient that becomes significant at
// plane p holds 2^p + 2^(p-1), a refinement bit adds +-2^(p-1). Integer index
// for 5/3 = mag >> 1; 9/7 reconstruction = mag * delta_b / 2.
//
// Robustness (review v1.0 section 4.2): passes are truncated to 3*numbps-2;
// nbytes > MAX_BYTES, numbps > MAGW-1 or numbps == 0 (when any pass is coded),
// or a zero/oversized block
// set err_t1 (sticky until err_clr) and the block is output as zeros. The
// segment bytes are always consumed so the upstream stream stays aligned.
//
// Output: one code-block row per beat (32 lanes, sign + magnitude; lanes at
// or beyond the block width are zero), so a 32x32 block leaves in 32 cycles.
//
// Throughput (v1): a stripe column with no coefficient to code in the current
// pass is skipped in one cycle (the membership of its 4 rows is evaluated
// together); otherwise one scan position per cycle and two or more cycles per
// MQ decision. Several cores run in parallel in t1_cluster.sv.
//
// Magnitudes live in 32 banks (one per column, 32 x MAGW each, one write and
// one asynchronous read port: one MLAB per bank on Stratix 10). The scan reads
// bank x at row y; the output reads row y of all banks.
module t1_core #(
    parameter integer MAGW      = 20,
    parameter integer TAGW      = 32,
    parameter integer MAX_BYTES = 4096
) (
    input  wire            clk,
    input  wire            rst,

    input  wire            cmd_valid,
    output wire            cmd_ready,
    input  wire [5:0]      cmd_w,        // 1..32
    input  wire [5:0]      cmd_h,        // 1..32
    input  wire [1:0]      cmd_orient,   // 0 LL, 1 HL, 2 LH, 3 HH
    input  wire [4:0]      cmd_numbps,   // Mb + 1 - zero bit-planes
    input  wire [7:0]      cmd_npasses,
    input  wire [15:0]     cmd_nbytes,
    input  wire [TAGW-1:0] cmd_tag,

    input  wire [7:0]      s_data,
    input  wire            s_valid,
    output wire            s_ready,

    output reg               out_valid,
    input  wire              out_ready,
    output reg  [31:0]       out_neg,      // per lane (x), 1 = negative
    output reg  [32*MAGW-1:0] out_mag,     // lane x at [x*MAGW +: MAGW]
    output reg  [4:0]        out_y,        // row within the block
    output reg  [5:0]        out_w,        // block width (lanes in use)
    output reg               out_last,     // last row of the block
    output reg  [TAGW-1:0]   out_tag,

    output reg             err_t1,
    input  wire            err_clr,
    output wire            busy
);
    localparam [3:0] S_IDLE  = 4'd0;
    localparam [3:0] S_INIT  = 4'd1;
    localparam [3:0] S_INITW = 4'd2;
    localparam [3:0] S_SCAN  = 4'd3;
    localparam [3:0] S_ISSUE = 4'd4;
    localparam [3:0] S_WAIT  = 4'd5;
    localparam [3:0] S_FIN   = 4'd6;
    localparam [3:0] S_FINW  = 4'd7;
    localparam [3:0] S_OUT   = 4'd8;
    localparam [3:0] S_RLSC  = 4'd9;

    localparam [2:0] A_ZC = 3'd0;
    localparam [2:0] A_SC = 3'd1;
    localparam [2:0] A_MR = 3'd2;
    localparam [2:0] A_RL = 3'd3;
    localparam [2:0] A_U1 = 3'd4;
    localparam [2:0] A_U2 = 3'd5;

    localparam [1:0] P_SPP = 2'd0;
    localparam [1:0] P_MRP = 2'd1;
    localparam [1:0] P_CUP = 2'd2;

    reg [3:0]  state;
    reg [5:0]  bw, bh;
    reg [1:0]  orient;
    reg [7:0]  passes_left;
    reg [4:0]  bp;
    reg [1:0]  ptype;
    reg        decode_en;
    reg [15:0] nbytes;

    reg [4:0]  cx_x;
    reg [5:0]  y0;
    reg [1:0]  kk;
    reg [2:0]  act;
    reg [4:0]  cx_reg;
    reg        sc_xor;
    reg        u_hi;
    reg        from_spp;

    reg [1023:0] sig, neg, vis, refd;

    reg [4:0]  oy;
    reg        o_done;

    // ------------------------------------------------------------------
    // MQ decoder
    // ------------------------------------------------------------------
    wire mq_ready, mq_ack, mq_bit, mq_finished;
    wire mq_init   = (state == S_INIT);
    wire mq_req    = (state == S_ISSUE) && mq_ready;
    wire mq_finish = (state == S_FIN) && mq_ready;

    mq_decoder u_mq (
        .clk(clk), .rst(rst),
        .init(mq_init), .seg_bytes(nbytes),
        .s_data(s_data), .s_valid(s_valid), .s_ready(s_ready),
        .ready(mq_ready), .dec_req(mq_req), .dec_cx(cx_reg),
        .dec_ack(mq_ack), .dec_bit(mq_bit),
        .finish(mq_finish), .finished(mq_finished)
    );

    assign cmd_ready = (state == S_IDLE);
    assign busy = (state != S_IDLE);

    // ------------------------------------------------------------------
    // Neighbourhood of the current position
    // ------------------------------------------------------------------
    wire [5:0] cy = y0 + {4'd0, kk};
    wire [4:0] cyy = cy[4:0];
    wire [9:0] ci = {cyy, cx_x};

    wire has_l = (cx_x != 5'd0);
    wire has_r = ({1'b0, cx_x} + 6'd1 < bw);
    wire has_u = (cy != 6'd0);
    wire has_d = (cy + 6'd1 < bh);
    wire [4:0] xl = cx_x - 5'd1, xr = cx_x + 5'd1;
    wire [4:0] yu = cyy - 5'd1, yd = cyy + 5'd1;

    wire s_l  = has_l && sig[{cyy, xl}];
    wire s_r  = has_r && sig[{cyy, xr}];
    wire s_u  = has_u && sig[{yu, cx_x}];
    wire s_d  = has_d && sig[{yd, cx_x}];
    wire s_ul = has_u && has_l && sig[{yu, xl}];
    wire s_ur = has_u && has_r && sig[{yu, xr}];
    wire s_dl = has_d && has_l && sig[{yd, xl}];
    wire s_dr = has_d && has_r && sig[{yd, xr}];
    wire n_l  = s_l && neg[{cyy, xl}];
    wire n_r  = s_r && neg[{cyy, xr}];
    wire n_u  = s_u && neg[{yu, cx_x}];
    wire n_d  = s_d && neg[{yd, cx_x}];

    wire [1:0] nh = {1'b0, s_l} + {1'b0, s_r};
    wire [1:0] nv = {1'b0, s_u} + {1'b0, s_d};
    wire [2:0] nd = {2'd0, s_ul} + {2'd0, s_ur} + {2'd0, s_dl} + {2'd0, s_dr};
    wire nbr_any = s_l | s_r | s_u | s_d | s_ul | s_ur | s_dl | s_dr;

    // ------------------------------------------------------------------
    // Magnitude banks
    // ------------------------------------------------------------------
    wire [4:0]      mag_raddr = (state == S_OUT) ? oy : cyy;
    wire [MAGW-1:0] mag_rd [0:31];
    wire [MAGW-1:0] mag_c = mag_rd[cx_x];
    reg             mag_we;
    reg  [MAGW-1:0] mag_wd;

    genvar gb;
    generate
        for (gb = 0; gb < 32; gb = gb + 1) begin : g_mag
            reg [MAGW-1:0] m [0:31];
            always @(posedge clk)
                if (mag_we && cx_x == gb[4:0]) m[cyy] <= mag_wd;
            assign mag_rd[gb] = m[mag_raddr];
        end
    endgenerate

    wire sig_c = sig[ci];
    wire vis_c = vis[ci];
    wire ref_c = refd[ci];

    function [4:0] zc_ctx(input [1:0] o, input [1:0] h_in, input [1:0] v_in, input [2:0] d);
        reg [1:0] h, v;
        reg [2:0] hv;
        begin
            h = (o == 2'd1) ? v_in : h_in;
            v = (o == 2'd1) ? h_in : v_in;
            hv = {1'b0, h} + {1'b0, v};
            if (o == 2'd3) begin
                if (d >= 3'd3) zc_ctx = 5'd8;
                else if (d == 3'd2) zc_ctx = (hv >= 3'd1) ? 5'd7 : 5'd6;
                else if (d == 3'd1) zc_ctx = (hv >= 3'd2) ? 5'd5 : (hv == 3'd1) ? 5'd4 : 5'd3;
                else zc_ctx = (hv >= 3'd2) ? 5'd2 : (hv == 3'd1) ? 5'd1 : 5'd0;
            end else begin
                if (h == 2'd2) zc_ctx = 5'd8;
                else if (h == 2'd1) zc_ctx = (v != 2'd0) ? 5'd7 : (d != 3'd0) ? 5'd6 : 5'd5;
                else if (v == 2'd2) zc_ctx = 5'd4;
                else if (v == 2'd1) zc_ctx = 5'd3;
                else zc_ctx = (d >= 3'd2) ? 5'd2 : (d == 3'd1) ? 5'd1 : 5'd0;
            end
        end
    endfunction

    // Sign context (Table D.3): per direction the sum of +1 (positive) and -1
    // (negative) significant neighbours, clamped to -1/0/+1.
    wire [1:0] hcnt_p = {1'b0, s_l && !n_l} + {1'b0, s_r && !n_r};
    wire [1:0] hcnt_n = {1'b0, n_l} + {1'b0, n_r};
    wire [1:0] vcnt_p = {1'b0, s_u && !n_u} + {1'b0, s_d && !n_d};
    wire [1:0] vcnt_n = {1'b0, n_u} + {1'b0, n_d};
    // 2-bit codes: 01 = +1, 00 = 0, 11 = -1
    wire [1:0] hc = (hcnt_p > hcnt_n) ? 2'b01 : (hcnt_p < hcnt_n) ? 2'b11 : 2'b00;
    wire [1:0] vc = (vcnt_p > vcnt_n) ? 2'b01 : (vcnt_p < vcnt_n) ? 2'b11 : 2'b00;
    reg [4:0] sc_cx;
    reg       sc_x;
    always @(*) begin
        case ({hc, vc})
            4'b01_01: begin sc_cx = 5'd13; sc_x = 1'b0; end
            4'b01_00: begin sc_cx = 5'd12; sc_x = 1'b0; end
            4'b01_11: begin sc_cx = 5'd11; sc_x = 1'b0; end
            4'b00_01: begin sc_cx = 5'd10; sc_x = 1'b0; end
            4'b00_00: begin sc_cx = 5'd9;  sc_x = 1'b0; end
            4'b00_11: begin sc_cx = 5'd10; sc_x = 1'b1; end
            4'b11_01: begin sc_cx = 5'd11; sc_x = 1'b1; end
            4'b11_00: begin sc_cx = 5'd12; sc_x = 1'b1; end
            default:  begin sc_cx = 5'd13; sc_x = 1'b1; end   // 11_11
        endcase
    end

    wire [4:0] zc_cx = zc_ctx(orient, nh, nv, nd);
    wire [4:0] mr_cx = ref_c ? 5'd16 : (nbr_any ? 5'd15 : 5'd14);

    // Run-length eligibility: 4 full rows, none significant or visited and no
    // significant neighbour: the 3 x 6 window around the column is all zero.
    reg rl_ok;
    integer wy, wx, ry, rx;
    always @(*) begin
        rl_ok = ({1'b0, y0} + 7'd3 < {1'b0, bh});
        for (wy = -1; wy <= 4; wy = wy + 1) begin
            for (wx = -1; wx <= 1; wx = wx + 1) begin
                ry = {26'd0, y0} + wy;
                rx = {27'd0, cx_x} + wx;
                if (ry >= 0 && ry < {26'd0, bh} && rx >= 0 && rx < {26'd0, bw})
                    if (sig[ry * 32 + rx]) rl_ok = 1'b0;
            end
        end
        for (wy = 0; wy < 4; wy = wy + 1) begin
            ry = {26'd0, y0} + wy;
            if (ry < {26'd0, bh} && vis[ry * 32 + {27'd0, cx_x}]) rl_ok = 1'b0;
        end
    end

    // Membership of the 4 rows of the current stripe column in the current
    // pass (same conditions as the per-position tests in S_SCAN). Rows at or
    // after kk with no member are skipped in one cycle.
    reg [3:0] memb;
    integer mr, mdx, mdy, mxx, myy;
    reg     m_sig, m_vis, m_nbr;
    always @(*) begin
        for (mr = 0; mr < 4; mr = mr + 1) begin
            myy = {26'd0, y0} + mr;
            m_sig = 1'b0; m_vis = 1'b0; m_nbr = 1'b0;
            if (myy < {26'd0, bh}) begin
                m_sig = sig[myy * 32 + {27'd0, cx_x}];
                m_vis = vis[myy * 32 + {27'd0, cx_x}];
                for (mdy = -1; mdy <= 1; mdy = mdy + 1)
                    for (mdx = -1; mdx <= 1; mdx = mdx + 1) begin
                        mxx = {27'd0, cx_x} + mdx;
                        if ((mdx != 0 || mdy != 0) && myy + mdy >= 0 && myy + mdy < {26'd0, bh} &&
                            mxx >= 0 && mxx < {26'd0, bw})
                            if (sig[(myy + mdy) * 32 + mxx]) m_nbr = 1'b1;
                    end
                case (ptype)
                    P_SPP:   memb[mr] = !m_sig && m_nbr;
                    P_MRP:   memb[mr] = m_sig && !m_vis;
                    default: memb[mr] = !m_sig && !m_vis;
                endcase
            end else begin
                memb[mr] = 1'b0;
            end
        end
    end
    wire [3:0] memb_gt = memb & (4'hE << kk);     // rows after kk
    wire [1:0] next_memb = memb_gt[0] ? 2'd0 : memb_gt[1] ? 2'd1 : memb_gt[2] ? 2'd2 : 2'd3;

    wire [MAGW-1:0] one_bp  = {{(MAGW-1){1'b0}}, 1'b1} << bp;
    wire [MAGW-1:0] half_bp = one_bp >> 1;

    // Advance to the next scan position; returns via next-state regs.
    wire last_row_in_stripe = (kk == 2'd3) || (cy + 6'd1 >= bh);
    wire last_col = ({1'b0, cx_x} + 6'd1 >= bw);
    wire last_stripe = (y0 + 6'd4 >= bh);

    task automatic next_column;
        begin
            kk <= 2'd0;
            if (!last_col) begin
                cx_x <= cx_x + 5'd1;
                state <= S_SCAN;
            end else begin
                cx_x <= 5'd0;
                if (!last_stripe) begin
                    y0 <= y0 + 6'd4;
                    state <= S_SCAN;
                end else begin
                    end_pass;
                end
            end
        end
    endtask

    task automatic end_pass;
        begin
            y0 <= 6'd0;
            if (ptype == P_CUP) begin
                vis <= 1024'd0;
                ptype <= P_SPP;
                bp <= bp - 5'd1;
            end else begin
                ptype <= ptype + 2'd1;
            end
            passes_left <= passes_left - 8'd1;
            state <= (passes_left == 8'd1) ? S_FIN : S_SCAN;
        end
    endtask

    task automatic advance;
        begin
            if (!last_row_in_stripe) begin
                kk <= kk + 2'd1;
                state <= S_SCAN;
            end else begin
                next_column;
            end
        end
    endtask

    // No decision at the current row: jump to the next member row of the
    // column, or past the column when there is none.
    task automatic skip;
        begin
            if (memb_gt != 4'd0) begin
                kk <= next_memb;
                state <= S_SCAN;
            end else begin
                next_column;
            end
        end
    endtask

    wire [8:0] max_passes = {3'd0, cmd_numbps, 1'b0} + {4'd0, cmd_numbps} - 9'd2;  // 3*numbps-2
    wire cmd_bad = (cmd_w == 6'd0) || (cmd_w > 6'd32) || (cmd_h == 6'd0) || (cmd_h > 6'd32) ||
                   (cmd_nbytes > MAX_BYTES[15:0]) ||
                   ((cmd_npasses != 8'd0) &&
                    ((cmd_numbps == 5'd0) || ({27'd0, cmd_numbps} > MAGW - 1)));

    // magnitude write (sign coding sets, refinement adds or subtracts half)
    always @(*) begin
        mag_we = 1'b0;
        mag_wd = one_bp | half_bp;
        if (state == S_WAIT && mq_ack) begin
            if (act == A_SC) begin
                mag_we = 1'b1;
            end else if (act == A_MR) begin
                mag_we = 1'b1;
                mag_wd = mq_bit ? (mag_c + half_bp) : (mag_c - half_bp);
            end
        end
    end

    integer ol;
    wire [31:0] sig_row = sig[{oy, 5'd0} +: 32];
    always @(posedge clk) begin
        if (rst) begin
            state <= S_IDLE;
            bw <= 6'd0; bh <= 6'd0; orient <= 2'd0;
            passes_left <= 8'd0; bp <= 5'd0; ptype <= P_CUP;
            decode_en <= 1'b0; nbytes <= 16'd0;
            cx_x <= 5'd0; y0 <= 6'd0; kk <= 2'd0;
            act <= A_ZC; cx_reg <= 5'd0; sc_xor <= 1'b0; u_hi <= 1'b0; from_spp <= 1'b0;
            sig <= 1024'd0; neg <= 1024'd0; vis <= 1024'd0; refd <= 1024'd0;
            out_valid <= 1'b0; out_neg <= 32'd0; out_mag <= {(32*MAGW){1'b0}};
            out_y <= 5'd0; out_w <= 6'd0; out_last <= 1'b0;
            out_tag <= {TAGW{1'b0}};
            oy <= 5'd0; o_done <= 1'b0;
            err_t1 <= 1'b0;
        end else begin
            if (err_clr) err_t1 <= 1'b0;
            case (state)
                S_IDLE: if (cmd_valid) begin
                    bw <= cmd_w; bh <= cmd_h; orient <= cmd_orient;
                    bp <= cmd_numbps - 5'd1;
                    ptype <= P_CUP;
                    passes_left <= ({1'b0, cmd_npasses} > max_passes) ? max_passes[7:0] : cmd_npasses;
                    decode_en <= !cmd_bad && (cmd_npasses != 8'd0);
                    if (cmd_bad) err_t1 <= 1'b1;
                    nbytes <= cmd_nbytes;
                    out_tag <= cmd_tag;
                    cx_x <= 5'd0; y0 <= 6'd0; kk <= 2'd0;
                    sig <= 1024'd0; neg <= 1024'd0; vis <= 1024'd0; refd <= 1024'd0;
                    state <= S_INIT;
                end
                S_INIT: state <= S_INITW;
                S_INITW: if (mq_ready) state <= (decode_en && passes_left != 8'd0) ? S_SCAN : S_FIN;
                S_SCAN: begin
                    from_spp <= (ptype == P_SPP);
                    case (ptype)
                        P_SPP: if (!sig_c && nbr_any) begin
                            act <= A_ZC; cx_reg <= zc_cx; state <= S_ISSUE;
                        end else skip;
                        P_MRP: if (sig_c && !vis_c) begin
                            act <= A_MR; cx_reg <= mr_cx; state <= S_ISSUE;
                        end else skip;
                        default: if (kk == 2'd0 && rl_ok) begin
                            act <= A_RL; cx_reg <= 5'd17; state <= S_ISSUE;
                        end else if (!sig_c && !vis_c) begin
                            act <= A_ZC; cx_reg <= zc_cx; state <= S_ISSUE;
                        end else skip;
                    endcase
                end
                S_ISSUE: if (mq_ready) state <= S_WAIT;
                S_WAIT: if (mq_ack) begin
                    case (act)
                        A_ZC: begin
                            if (mq_bit) begin
                                act <= A_SC; cx_reg <= sc_cx; sc_xor <= sc_x;
                                state <= S_ISSUE;
                            end else begin
                                if (from_spp) vis[ci] <= 1'b1;
                                advance;
                            end
                        end
                        A_SC: begin
                            sig[ci] <= 1'b1;
                            neg[ci] <= mq_bit ^ sc_xor;
                            if (from_spp) vis[ci] <= 1'b1;
                            advance;
                        end
                        A_MR: begin
                            refd[ci] <= 1'b1;
                            advance;
                        end
                        A_RL: begin
                            if (mq_bit) begin
                                act <= A_U1; cx_reg <= 5'd18; state <= S_ISSUE;
                            end else begin
                                next_column;
                            end
                        end
                        A_U1: begin
                            u_hi <= mq_bit;
                            act <= A_U2; cx_reg <= 5'd18; state <= S_ISSUE;
                        end
                        default: begin  // A_U2: jump to row r, decode its sign next
                            kk <= {u_hi, mq_bit};
                            state <= S_RLSC;
                        end
                    endcase
                end
                S_RLSC: begin  // run-length hit: sign of row r (context from the new position)
                    act <= A_SC; cx_reg <= sc_cx; sc_xor <= sc_x;
                    state <= S_ISSUE;
                end
                S_FIN: if (mq_ready) state <= S_FINW;
                S_FINW: if (mq_finished) begin
                    oy <= 5'd0; o_done <= 1'b0;
                    state <= S_OUT;
                end
                S_OUT: begin
                    if (out_valid && out_ready) out_valid <= 1'b0;
                    if (!out_valid || out_ready) begin
                        if (!o_done) begin
                            out_valid <= 1'b1;
                            out_neg <= sig_row & neg[{oy, 5'd0} +: 32];
                            for (ol = 0; ol < 32; ol = ol + 1)
                                out_mag[ol*MAGW +: MAGW] <= sig_row[ol] ? mag_rd[ol] : {MAGW{1'b0}};
                            out_y <= oy;
                            out_w <= bw;
                            out_last <= ({1'b0, oy} + 6'd1 == bh);
                            oy <= oy + 5'd1;
                            if ({1'b0, oy} + 6'd1 == bh) o_done <= 1'b1;
                        end else begin
                            state <= S_IDLE;
                        end
                    end
                end
                default: state <= S_IDLE;
            endcase
        end
    end

endmodule

`default_nettype wire
