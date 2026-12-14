`default_nettype none

// Tier-2 decoder: packet headers and code-block data dispatch (T.800 Annex B).
//
// Input: coding parameters from codestream_parser and the concatenated tile
// body bytes. Output: one command per code-block, in packet order and, within a
// packet, subband by subband in raster order inside the precinct, followed by
// exactly cmd_nbytes body bytes on o_*. The command fields match t1_core's cmd_* inputs plus the
// block's position (component, resolution, subband index, code-block grid x/y).
//
// Every code-block of every packet is emitted, including blocks that are not
// included (npasses = 0, nbytes = 0): the downstream coef_writer then writes
// zeros, so the coefficient store never keeps data from an earlier frame.
//
// Profile (same as codestream_parser): one tile at the origin, one quality
// layer, 32x32 code-blocks. With one layer every code-block is coded at most
// once, so Lblock and the tag trees are per packet.
//
// SOP / EPH (T.800 A.8.1 / A.8.2, COD Scod bits 1 / 2 as cfg_sop / cfg_eph):
// with cfg_sop a packet may start with an SOP marker segment (FF91, Lsop = 4,
// Nsop); it is skipped. Nsop is compared with the packet's index in the tile
// (counted from 0 over all tile-parts, mod 65536); a mismatch only sets the
// sticky warn_nsop and the packet is decoded. With cfg_eph every packet header
// must be followed by EPH (FF92), which is skipped. Without the Scod bit the
// markers are errors: an SOP at a packet start, a header byte after 0xFF with
// its top bit set (a stuffed byte never has one, so an FF91 / FF92 inside or
// at the start of a header is caught), and FF90..FFFF in the code-block data
// of a packet (T.800 A.1.3; covers an EPH in front of the body). The check
// costs one cycle per packet (two when the packet starts with 0xFF) plus the
// six SOP / two EPH bytes, nothing per header bit or body byte.
//
// Precincts: cfg_pp holds {PPy, PPx} per resolution (15 = one precinct). A
// precinct of resolution r covers 2^(PPx - (r > 0)) samples of each subband,
// i.e. a whole number of 32x32 code-blocks (the parser rejects smaller ones);
// DCI 2K/4K use PPx = PPy = 7 at r = 0 and 8 above (128 / 256).
//
// Packet order: the progression list cfg_poc (cfg_npoc entries, from POC, or
// the single COD progression) is walked entry by entry. Each entry gives a
// resolution range [rs, re) and component range [cs, ce) (clamped to NL+1 and
// the component count) and an order:
//   LRCP / RLCP  r, c, precinct (raster)
//   RPCL         r, precinct (raster), c
//   PCRL         y, x, c, r      (positions on the reference grid)
//   CPRL         c, y, x, r
// In PCRL/CPRL the position steps by the smallest precinct size on the
// reference grid, 2^min(PPx_r + NL - r); resolution r has a packet at (x, y)
// when both are multiples of 2^(PP_r + NL - r) (OpenJPEG pi.c, tile at the
// origin, no subsampling). The parser guarantees the entries cover every
// (r, c) pair exactly once.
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
// err_code: 1 precinct larger than MAXCB x MAXCB code-blocks, subband wider or
// taller than 128 code-blocks, or packet with more than MAX_DESC code-blocks,
// 2 tile data ended inside a packet, 3 zero bit-plane tag tree overflow,
// 4 code-block length >= 65536 bytes, 5 marker inside a packet header (byte
// after 0xFF with the top bit set), 6 SOP without the Scod SOP bit or with
// Lsop != 4, 7 EPH missing after a packet header (Scod EPH bit set),
// 8 marker (FF90..FFFF) inside the code-block data of a packet.
module tier2_packet_parser #(
    parameter integer MAXCB    = 64,     // max code-blocks per subband row/column
    parameter integer MAX_DESC = 8192,   // max code-blocks per packet
    parameter integer NPOC     = 8       // progression entries
) (
    input  wire              clk,
    input  wire              rst,

    input  wire              cfg_valid,
    input  wire [15:0]       cfg_width,
    input  wire [15:0]       cfg_height,
    input  wire [1:0]        cfg_ncomp,
    input  wire [2:0]        cfg_nl,
    input  wire [2:0]        cfg_guard,
    input  wire [19*5-1:0]   cfg_expn,
    input  wire [7*8-1:0]    cfg_pp,      // {PPy, PPx} per resolution
    input  wire [3:0]        cfg_npoc,    // progression entries (1..NPOC)
    input  wire [NPOC*13-1:0] cfg_poc,    // {prog[2:0], ce[1:0], cs[1:0], re[2:0], rs[2:0]}
    input  wire              cfg_sop,     // packets may start with SOP
    input  wire              cfg_eph,     // packet headers end with EPH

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
    output reg               err_range,
    output reg               warn_nsop,   // an SOP's Nsop was not the packet index

    // packet start (one cycle, before its first header byte is taken), for
    // dci_checker's tile-part placement check
    output reg               pkt_start,
    output reg  [1:0]        pkt_comp,
    output reg  [2:0]        pkt_res
);
    localparam integer LV  = $clog2(MAXCB) + 1;           // tag tree levels
    localparam integer TA  = $clog2((MAXCB * MAXCB * 4) / 3 + 1);
    localparam integer KW  = $clog2(MAX_DESC);
    localparam integer CBW = $clog2(MAXCB) + 1;           // code-block count width

    localparam [5:0] S_IDLE  = 6'd0;
    localparam [5:0] S_PKT   = 6'd1;
    localparam [5:0] S_PCHK  = 6'd2;
    localparam [5:0] S_PRES  = 6'd3;
    localparam [5:0] S_BSET  = 6'd4;
    localparam [5:0] S_LVL   = 6'd5;
    localparam [5:0] S_CLR   = 6'd6;
    localparam [5:0] S_BLK   = 6'd7;
    localparam [5:0] S_TTA   = 6'd8;
    localparam [5:0] S_TTR   = 6'd9;
    localparam [5:0] S_TTL   = 6'd10;
    localparam [5:0] S_TTW   = 6'd11;
    localparam [5:0] S_NP0   = 6'd12;
    localparam [5:0] S_NP1   = 6'd13;
    localparam [5:0] S_BITS  = 6'd14;
    localparam [5:0] S_LB    = 6'd15;
    localparam [5:0] S_STORE = 6'd16;
    localparam [5:0] S_NBLK  = 6'd17;
    localparam [5:0] S_ALIGN = 6'd18;
    localparam [5:0] S_EBSET = 6'd19;
    localparam [5:0] S_ERD   = 6'd20;
    localparam [5:0] S_ECMD  = 6'd21;
    localparam [5:0] S_FWD   = 6'd22;
    localparam [5:0] S_NEXT  = 6'd23;
    localparam [5:0] S_DRAIN = 6'd24;
    localparam [5:0] S_DONE  = 6'd25;
    localparam [5:0] S_ERR   = 6'd26;
    localparam [5:0] S_TTD   = 6'd27;
    localparam [5:0] S_ENT   = 6'd28;
    localparam [5:0] S_CAND  = 6'd29;
    localparam [5:0] S_ADV   = 6'd30;
    localparam [5:0] S_SOP0  = 6'd31;   // packet start: first byte 0xFF?
    localparam [5:0] S_SOP1  = 6'd32;   // second byte: 0x91 = SOP
    localparam [5:0] S_SOPB  = 6'd33;   // Lsop, Nsop
    localparam [5:0] S_EPH0  = 6'd34;   // EPH after the header
    localparam [5:0] S_EPH1  = 6'd35;

    // return points of the tag tree and multi-bit reads
    localparam [2:0] R_INC  = 3'd0;
    localparam [2:0] R_ZBP  = 3'd1;
    localparam [2:0] R_NP2  = 3'd2;
    localparam [2:0] R_NP5  = 3'd3;
    localparam [2:0] R_NP7  = 3'd4;
    localparam [2:0] R_LEN  = 3'd5;

    reg [5:0]  state;

    // packet loop
    reg [2:0]  p_r;
    reg [1:0]  p_c;
    reg [15:0] p_px, p_py;    // precinct column / row in resolution p_r
    reg [31:0] pos_x, pos_y;  // reference-grid position (PCRL, CPRL)
    reg        present;

    // current progression entry
    reg [3:0]  e_i;
    reg [2:0]  e_rs, e_re, e_prog;
    reg [1:0]  e_cs, e_ce;

    // the (up to) three subbands of the current packet
    reg [15:0] bw   [0:2];
    reg [15:0] bh   [0:2];
    reg [7:0]  px0  [0:2];    // precinct code-block range of each band slot
    reg [7:0]  py0  [0:2];
    reg [7:0]  px1  [0:2];
    reg [7:0]  py1  [0:2];
    reg [1:0]  bi;            // current band slot
    reg [1:0]  nbnd;          // bands in packet (1 or 3)

    // code-block loop (global code-block grid position in the subband)
    reg [7:0]     cx, cy;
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

    // SOP / EPH and marker checks
    reg [15:0] pkt_no;        // packets started in the tile
    reg [15:0] pkt_cur;       // index of the current packet
    reg [1:0]  sop_i;         // SOP segment byte (Lsop hi, lo, Nsop hi, lo)
    reg [7:0]  sop_hi;
    reg        fwd_ff;        // previous code-block data byte was 0xFF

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

    // ------------------------------------------------ precincts and positions
    wire [2:0]  lvl_r = cfg_nl - p_r;                      // resolution level
    wire [3:0]  ppx_r = cfg_pp[{3'd0, p_r} * 8 +: 4];
    wire [3:0]  ppy_r = cfg_pp[{3'd0, p_r} * 8 + 4 +: 4];
    wire [15:0] rw_r  = bdim(cfg_width,  lvl_r, 1'b0);
    wire [15:0] rh_r  = bdim(cfg_height, lvl_r, 1'b0);
    wire [31:0] pw_r  = ({16'd0, rw_r} + (32'd1 << ppx_r) - 32'd1) >> ppx_r;
    wire [31:0] ph_r  = ({16'd0, rh_r} + (32'd1 << ppy_r) - 32'd1) >> ppy_r;
    wire [4:0]  sx_r  = {1'b0, ppx_r} + {2'd0, lvl_r};
    wire [4:0]  sy_r  = {1'b0, ppy_r} + {2'd0, lvl_r};
    wire        al_x  = ((pos_x & ((32'd1 << sx_r) - 32'd1)) == 32'd0);
    wire        al_y  = ((pos_y & ((32'd1 << sy_r) - 32'd1)) == 32'd0);
    // band-domain precinct exponent minus the code-block exponent
    wire [3:0]  pbx   = ppx_r - ((p_r != 3'd0) ? 4'd6 : 4'd5);
    wire [3:0]  pby   = ppy_r - ((p_r != 3'd0) ? 4'd6 : 4'd5);

    // smallest precinct step on the reference grid over all resolutions
    reg [4:0] sxmin, symin;
    integer   q;
    always @* begin
        sxmin = 5'd31;
        symin = 5'd31;
        for (q = 0; q < 7; q = q + 1) begin
            if (q <= {29'd0, cfg_nl}) begin
                if ({1'b0, cfg_pp[q*8 +: 4]} + 5'(cfg_nl) - 5'(q) < sxmin)
                    sxmin = {1'b0, cfg_pp[q*8 +: 4]} + 5'(cfg_nl) - 5'(q);
                if ({1'b0, cfg_pp[q*8 + 4 +: 4]} + 5'(cfg_nl) - 5'(q) < symin)
                    symin = {1'b0, cfg_pp[q*8 + 4 +: 4]} + 5'(cfg_nl) - 5'(q);
            end
        end
    end
    wire [31:0] nx_x = pos_x + (32'd1 << sxmin);
    wire [31:0] nx_y = pos_y + (32'd1 << symin);
    wire        end_x = (nx_x >= {16'd0, cfg_width});
    wire        end_y = (nx_y >= {16'd0, cfg_height});

    // entry fields
    wire [12:0] ent     = cfg_poc[e_i * 13 +: 13];
    wire [2:0]  nl1     = cfg_nl + 3'd1;
    wire [2:0]  ent_re  = (ent[5:3] > nl1) ? nl1 : ent[5:3];
    wire [1:0]  ent_ce  = (ent[9:8] > cfg_ncomp) ? cfg_ncomp : ent[9:8];
    wire        last_r  = (p_r + 3'd1 == e_re);
    wire        last_c  = (p_c + 2'd1 == e_ce);
    wire        last_px = ({16'd0, p_px} + 32'd1 >= pw_r);
    wire        last_py = ({16'd0, p_py} + 32'd1 >= ph_r);

    wire [1:0] orient = (p_r == 3'd0) ? 2'd0 : (bi + 2'd1);
    wire [4:0] bidx   = (p_r == 3'd0) ? 5'd0 : (5'd3 * {2'd0, p_r - 3'd1} + {3'd0, bi} + 5'd1);
    wire [4:0] expn_b = cfg_expn[bidx*5 +: 5];

    // code-block counts of the three band slots (valid in S_PCHK)
    // whole-subband code-block counts and the precinct's code-block range
    wire [11:0] ccnt_x [0:2];
    wire [11:0] ccnt_y [0:2];
    wire [11:0] pc_x0 [0:2];
    wire [11:0] pc_y0 [0:2];
    wire [11:0] pc_x1 [0:2];
    wire [11:0] pc_y1 [0:2];
    genvar g;
    generate
        for (g = 0; g < 3; g = g + 1) begin : g_cnt
            wire [31:0] sx0 = {16'd0, p_px} << pbx;
            wire [31:0] sy0 = {16'd0, p_py} << pby;
            wire [31:0] sx1 = sx0 + (32'd1 << pbx);
            wire [31:0] sy1 = sy0 + (32'd1 << pby);
            assign ccnt_x[g] = 12'(({1'b0, bw[g]} + 17'd31) >> 5);
            assign ccnt_y[g] = 12'(({1'b0, bh[g]} + 17'd31) >> 5);
            assign pc_x0[g]  = (sx0 >= {20'd0, ccnt_x[g]}) ? ccnt_x[g] : sx0[11:0];
            assign pc_y0[g]  = (sy0 >= {20'd0, ccnt_y[g]}) ? ccnt_y[g] : sy0[11:0];
            assign pc_x1[g]  = (sx1 >= {20'd0, ccnt_x[g]}) ? ccnt_x[g] : sx1[11:0];
            assign pc_y1[g]  = (sy1 >= {20'd0, ccnt_y[g]}) ? ccnt_y[g] : sy1[11:0];
        end
    endgenerate
    wire [11:0] pcnt_x [0:2];
    wire [11:0] pcnt_y [0:2];
    assign pcnt_x[0] = pc_x1[0] - pc_x0[0];
    assign pcnt_x[1] = pc_x1[1] - pc_x0[1];
    assign pcnt_x[2] = pc_x1[2] - pc_x0[2];
    assign pcnt_y[0] = pc_y1[0] - pc_y0[0];
    assign pcnt_y[1] = pc_y1[1] - pc_y0[1];
    assign pcnt_y[2] = pc_y1[2] - pc_y0[2];
    wire [24:0] pcnt_tot = {13'd0, pcnt_x[0]} * {13'd0, pcnt_y[0]} +
                           {13'd0, pcnt_x[1]} * {13'd0, pcnt_y[1]} +
                           {13'd0, pcnt_x[2]} * {13'd0, pcnt_y[2]};
    /* verilator lint_off WIDTHEXPAND */
    wire too_big = (pcnt_x[0] > MAXCB) || (pcnt_y[0] > MAXCB) ||
                   (pcnt_x[1] > MAXCB) || (pcnt_y[1] > MAXCB) ||
                   (pcnt_x[2] > MAXCB) || (pcnt_y[2] > MAXCB) ||
                   (ccnt_x[0] > 128) || (ccnt_y[0] > 128) ||
                   (ccnt_x[1] > 128) || (ccnt_y[1] > 128) ||
                   (ccnt_x[2] > 128) || (ccnt_y[2] > 128) ||
                   (pcnt_tot > MAX_DESC);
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

    // body bytes are offered only while the block has some left, so a consumer
    // that keeps o_ready high does not take the next block's or packet's bytes
    wire   fwd_on  = (state == S_FWD) && (fwd_cnt != 16'd0);
    assign t_ready = (state == S_FWD)   ? (o_ready && fwd_on) :
                     (state == S_ALIGN) ? (bbuf == 8'hFF) :
                     (state == S_DRAIN) ? 1'b1 :
                     (state == S_SOP0)  ? (t_data == 8'hFF) :
                     (state == S_SOP1)  ? (t_data == 8'h91 && cfg_sop) :
                     (state == S_SOPB || state == S_EPH0 || state == S_EPH1) ? 1'b1 :
                     (want_bit && need_fetch);
    // a fetched header byte that follows 0xFF must be a stuffed byte (top bit 0)
    wire hdr_mark = take && need_fetch && (bbuf == 8'hFF) && t_data[7];
    assign o_valid = fwd_on && t_valid;
    assign o_data  = t_data;

    // tag tree address of the current level
    wire [7:0]     rx = cx - px0[bi];
    wire [7:0]     ry = cy - py0[bi];
    wire [CBW-1:0] tx = CBW'(rx >> tt_lvl);
    wire [CBW-1:0] ty = CBW'(ry >> tt_lvl);
    wire [TA-1:0]  tt_addr = loff[tt_lvl[$clog2(LV)-1:0]] +
                             TA'(ty * lw[tt_lvl[$clog2(LV)-1:0]]) + TA'(tx);

    // emit-side numbps
    wire [7:0] numbps_s = {5'd0, cfg_guard} + {3'd0, expn_b} - {2'd0, desc_rd[29:24]};
    wire [15:0] bw_left = bw[bi] - {3'd0, cx, 5'd0};
    wire [15:0] bh_left = bh[bi] - {3'd0, cy, 5'd0};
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
            p_px       <= 16'd0;
            p_py       <= 16'd0;
            pos_x      <= 32'd0;
            pos_y      <= 32'd0;
            e_i        <= 4'd0;
            e_rs       <= 3'd0;
            e_re       <= 3'd0;
            e_cs       <= 2'd0;
            e_ce       <= 2'd0;
            e_prog     <= 3'd0;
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
            warn_nsop  <= 1'b0;
            pkt_no     <= 16'd0;
            pkt_cur    <= 16'd0;
            sop_i      <= 2'd0;
            sop_hi     <= 8'd0;
            fwd_ff     <= 1'b0;
            pkt_start  <= 1'b0;
            pkt_comp   <= 2'd0;
            pkt_res    <= 3'd0;
            for (i = 0; i < 3; i = i + 1) begin
                bw[i] <= 16'd0; bh[i] <= 16'd0;
                px0[i] <= 8'd0; py0[i] <= 8'd0; px1[i] <= 8'd0; py1[i] <= 8'd0;
            end
            for (i = 0; i < LV; i = i + 1) begin
                lw[i] <= '0; loff[i] <= '0;
            end
        end else begin
            pkt_start <= 1'b0;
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
                e_i   <= 4'd0;
                state <= S_ENT;
            end

            // ------------------------------------------------ packet sequence
            S_ENT: begin
                if (e_i == cfg_npoc || e_i == 4'(NPOC)) begin
                    state <= S_DRAIN;
                end else if (ent[2:0] >= ent_re || ent[7:6] >= ent_ce) begin
                    e_i <= e_i + 4'd1;                     // empty entry
                end else begin
                    e_rs   <= ent[2:0];
                    e_re   <= ent_re;
                    e_cs   <= ent[7:6];
                    e_ce   <= ent_ce;
                    e_prog <= ent[12:10];
                    p_r    <= ent[2:0];
                    p_c    <= ent[7:6];
                    p_px   <= 16'd0;
                    p_py   <= 16'd0;
                    pos_x  <= 32'd0;
                    pos_y  <= 32'd0;
                    state  <= S_CAND;
                end
            end
            S_CAND: begin
                if (e_prog == 3'd3 || e_prog == 3'd4) begin
                    // position orders: packet if (x, y) is a precinct origin of r
                    if (al_x && al_y) begin
                        p_px  <= 16'(pos_x >> sx_r);
                        p_py  <= 16'(pos_y >> sy_r);
                        state <= S_PKT;
                    end else begin
                        state <= S_ADV;
                    end
                end else begin
                    state <= S_PKT;
                end
            end
            S_ADV: begin
                state <= S_CAND;
                case (e_prog)
                3'd0, 3'd1: begin                          // LRCP, RLCP: r, c, p
                    if (!last_px) p_px <= p_px + 16'd1;
                    else begin
                        p_px <= 16'd0;
                        if (!last_py) p_py <= p_py + 16'd1;
                        else begin
                            p_py <= 16'd0;
                            if (!last_c) p_c <= p_c + 2'd1;
                            else begin
                                p_c <= e_cs;
                                if (!last_r) p_r <= p_r + 3'd1;
                                else begin e_i <= e_i + 4'd1; state <= S_ENT; end
                            end
                        end
                    end
                end
                3'd2: begin                                // RPCL: r, p, c
                    if (!last_c) p_c <= p_c + 2'd1;
                    else begin
                        p_c <= e_cs;
                        if (!last_px) p_px <= p_px + 16'd1;
                        else begin
                            p_px <= 16'd0;
                            if (!last_py) p_py <= p_py + 16'd1;
                            else begin
                                p_py <= 16'd0;
                                if (!last_r) p_r <= p_r + 3'd1;
                                else begin e_i <= e_i + 4'd1; state <= S_ENT; end
                            end
                        end
                    end
                end
                3'd3: begin                                // PCRL: y, x, c, r
                    if (!last_r) p_r <= p_r + 3'd1;
                    else begin
                        p_r <= e_rs;
                        if (!last_c) p_c <= p_c + 2'd1;
                        else begin
                            p_c <= e_cs;
                            if (!end_x) pos_x <= nx_x;
                            else begin
                                pos_x <= 32'd0;
                                if (!end_y) pos_y <= nx_y;
                                else begin e_i <= e_i + 4'd1; state <= S_ENT; end
                            end
                        end
                    end
                end
                default: begin                             // CPRL: c, y, x, r
                    if (!last_r) p_r <= p_r + 3'd1;
                    else begin
                        p_r <= e_rs;
                        if (!end_x) pos_x <= nx_x;
                        else begin
                            pos_x <= 32'd0;
                            if (!end_y) pos_y <= nx_y;
                            else begin
                                pos_y <= 32'd0;
                                if (!last_c) p_c <= p_c + 2'd1;
                                else begin e_i <= e_i + 4'd1; state <= S_ENT; end
                            end
                        end
                    end
                end
                endcase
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
                    px0[i] <= pc_x0[i][7:0];
                    py0[i] <= pc_y0[i][7:0];
                    px1[i] <= pc_x1[i][7:0];
                    py1[i] <= pc_y1[i][7:0];
                end
                if (too_big) begin
                    state    <= S_ERR;
                    error    <= 1'b1;
                    err_code <= 8'd1;
                end else if ((ccnt_x[0] == 12'd0 || ccnt_y[0] == 12'd0) &&
                             (ccnt_x[1] == 12'd0 || ccnt_y[1] == 12'd0) &&
                             (ccnt_x[2] == 12'd0 || ccnt_y[2] == 12'd0)) begin
                    state <= S_NEXT;               // empty resolution: no packet
                end else begin
                    state     <= S_SOP0;
                    pkt_start <= 1'b1;
                    pkt_comp  <= p_c;
                    pkt_res   <= p_r;
                    pkt_cur   <= pkt_no;
                    pkt_no    <= pkt_no + 16'd1;
                end
            end

            // ------------------------------------------------ SOP (packet start)
            // An SOP starts with FF91; a packet header can start with 0xFF but
            // the byte after it is a stuffed byte (top bit 0), so two bytes of
            // look-ahead tell them apart. Bytes are taken only when they are
            // an SOP; a header byte 0xFF is handed to the bit reader.
            S_SOP0: if (t_valid) begin
                state <= (t_data == 8'hFF) ? S_SOP1 : S_PRES;   // 0xFF taken
            end else if (starved) begin
                state    <= S_ERR;
                error    <= 1'b1;
                err_code <= 8'd2;
            end
            S_SOP1: if (t_valid) begin
                if (t_data == 8'h91) begin
                    if (cfg_sop) begin
                        sop_i <= 2'd0;
                        state <= S_SOPB;
                    end else begin
                        state    <= S_ERR;
                        error    <= 1'b1;
                        err_code <= 8'd6;
                    end
                end else begin
                    bbuf  <= 8'hFF;              // first header byte
                    bct   <= 4'd8;
                    state <= S_PRES;
                end
            end else if (starved) begin
                state    <= S_ERR;
                error    <= 1'b1;
                err_code <= 8'd2;
            end
            S_SOPB: if (t_valid) begin
                sop_i <= sop_i + 2'd1;
                case (sop_i)
                2'd0: if (t_data != 8'h00) begin
                    state <= S_ERR; error <= 1'b1; err_code <= 8'd6;
                end
                2'd1: if (t_data != 8'h04) begin
                    state <= S_ERR; error <= 1'b1; err_code <= 8'd6;
                end
                2'd2: sop_hi <= t_data;
                default: begin
                    if ({sop_hi, t_data} != pkt_cur) warn_nsop <= 1'b1;
                    state <= S_PRES;
                end
                endcase
            end else if (starved) begin
                state    <= S_ERR;
                error    <= 1'b1;
                err_code <= 8'd2;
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
                end else if (px1[bi] == px0[bi] || py1[bi] == py0[bi]) begin
                    bi <= bi + 2'd1;
                end else begin
                    gw      <= CBW'(px1[bi] - px0[bi]);
                    gh      <= CBW'(py1[bi] - py0[bi]);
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
                    cx    <= px0[bi];
                    cy    <= py0[bi];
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
                if (cx == px1[bi] - 8'd1) begin
                    cx <= px0[bi];
                    if (cy == py1[bi] - 8'd1) begin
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
                    bct    <= 4'd0;
                    bi     <= 2'd0;
                    ke     <= '0;
                    fwd_ff <= 1'b0;
                    state  <= cfg_eph ? S_EPH0 : S_EBSET;
                end else if (t_valid) begin
                    bbuf  <= 8'd0;        // stuffed byte consumed (t_ready)
                end else if (starved) begin
                    state    <= S_ERR;
                    error    <= 1'b1;
                    err_code <= 8'd2;
                end
            end

            // ------------------------------------------------ EPH
            S_EPH0, S_EPH1: if (t_valid) begin
                if (t_data != ((state == S_EPH0) ? 8'hFF : 8'h92)) begin
                    state    <= S_ERR;
                    error    <= 1'b1;
                    err_code <= 8'd7;
                end else begin
                    state <= (state == S_EPH0) ? S_EPH1 : S_EBSET;
                end
            end else if (starved) begin
                state    <= S_ERR;
                error    <= 1'b1;
                err_code <= 8'd7;
            end

            // ------------------------------------------------ dispatch
            S_EBSET: begin
                if (bi == nbnd) begin
                    state <= S_NEXT;
                end else if (px1[bi] == px0[bi] || py1[bi] == py0[bi]) begin
                    bi <= bi + 2'd1;
                end else begin
                    cx    <= px0[bi];
                    cy    <= py0[bi];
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
                    cmd_cbx     <= cx[6:0];
                    cmd_cby     <= cy[6:0];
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
                    if (cx == px1[bi] - 8'd1) begin
                        cx <= px0[bi];
                        if (cy == py1[bi] - 8'd1) begin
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
                    fwd_ff  <= (t_data == 8'hFF);
                    if (fwd_ff && t_data >= 8'h90) begin   // marker in the data
                        state    <= S_ERR;
                        error    <= 1'b1;
                        err_code <= 8'd8;
                    end
                end else if (starved) begin
                    state    <= S_ERR;
                    error    <= 1'b1;
                    err_code <= 8'd2;
                end
            end

            // ------------------------------------------------ next packet
            S_NEXT: state <= S_ADV;
            S_DRAIN: begin
                // bytes after the last packet are ignored
                if (starved) begin
                    done  <= 1'b1;
                    state <= S_DONE;
                end
            end
            default: ;   // S_DONE, S_ERR
            endcase

            // marker inside the packet header
            if (hdr_mark) begin
                state    <= S_ERR;
                error    <= 1'b1;
                err_code <= 8'd5;
            end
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
