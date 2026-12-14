`default_nettype none

// DCI codestream conformance checker (passive, one frame SOC..EOC).
//
// Watches the codestream bytes that enter the front end (s_acc = a byte was
// taken) and sets one sticky bit per broken rule. It never stalls the stream
// and does not change decoding: codestream_parser still decides what it can
// decode, this block says whether the frame is a conforming DCI frame.
// tools/j2kref/dci_check.py is the bit-exact reference (same bit numbers) and
// lists the clauses of DCI 1.4.5 section 4.3.3 and ISO/IEC 15444-1 Table A.46
// behind each rule.
//
// dci_viol (sticky)
//   0 RSIZ      Rsiz not 3 (2K) / 4 (4K)
//   1 SIZE      Xsiz/Ysiz zero or above 2048x1080 (Rsiz 4: 4096x2160)
//   2 ORIGIN    image or tile origin not (0, 0)
//   3 TILES     more than one tile
//   4 NCOMP     Csiz != 3
//   5 DEPTH     Ssiz != 11 (12 bit unsigned)
//   6 SUBSAMP   XRsiz / YRsiz != 1
//   7 SCOD      Scod / Scoc not 0000 0esp with p = 1 (SOP/EPH are allowed)
//   8 PROG      progression not CPRL
//   9 LAYERS    more than one quality layer
//  10 LEVELS    NL > 5 (2K) or outside 1..6 (4K), or a COC with another NL
//  11 CBLK      code-blocks not 32x32
//  12 CBSTYLE   code-block style != 0
//  13 PRECINCT  precincts not 128x128 at r = 0 and 256x256 above
//  14 HDRPOS    COD/COC/QCD/QCC in a tile-part header
//  15 RGN       RGN marker segment
//  16 PPMPPT    PPM or PPT marker segment
//  17 POC       2K: any POC; 4K: not exactly one main-header POC equal to
//               (0,0,1,NL,3,CPRL) (NL,0,1,NL+1,3,CPRL)
//  18 NOTLM     no TLM in the main header
//  19 TLM       TLM disagrees with the tile-parts (Ztlm order, entry count,
//               Ttlm != 0, Ptlm != Psot, ST = 3, partial entry, > 8 entries)
//  20 TILEPARTS not 3 (2K) / 6 (4K) tile-parts, Isot != 0, TPsot out of
//               sequence, TNsot neither 0 nor 3 / 6
//  21 TPCONTENT a packet in the wrong tile-part (2K: tile-part c = component
//               c; 4K: c = component c resolutions 0..NL-1, 3+c = resolution NL)
//  22 FRAMESIZE frame bytes (SOC..EOC) > lim_frame
//  23 COMPSIZE  Psot of one of the first three tile-parts > lim_comp
//  24 ERRPROT   ISO 15444-11 error protection marker (FF66..FF69)
//  25 STRUCT    no SOC, SIZ not first, SIZ/COD/QCD/SOT/EOC missing, bad
//               segment length, Psot = 0, TLM in a tile-part header, filter
//               value > 1, no marker where one is expected
// dci_warn (sticky): 0 5/3 filter, 1 TNsot = 0, 2 TLM with ST = 0
//
// lim_frame / lim_comp: host registers, the frame rate is not in the
// codestream. DCI 1.4.5 4.3.3: 24 fps 1302083 / 1041666 (2K and 4K),
// 48 fps (2K only) 651041 / 520833.
//
// Bits 0..20, 22..25 are final when dci_done rises (EOC, or the last byte
// s_last). Bit 21 is checked per packet from tier2_packet_parser (pkt_start
// with the packet's component and resolution, t_take = one tile-body byte
// taken by Tier-2): it is final once Tier-2 is done, and it is left out when
// STRUCT is set or Tier-2 stopped with an error (t2_err; Tier-2 may stop
// anywhere in a broken frame, and the model judges only a complete packet
// walk). err = |dci_viol.
module dci_checker (
    input  wire        clk,
    input  wire        rst,

    input  wire [7:0]  s_data,
    input  wire        s_acc,
    input  wire        s_last,

    input  wire [31:0] lim_frame,
    input  wire [31:0] lim_comp,

    input  wire        pkt_start,
    input  wire [1:0]  pkt_comp,
    input  wire [2:0]  pkt_res,
    input  wire        t_take,
    input  wire        t2_err,      // Tier-2 stopped with an error (sticky)

    output wire [25:0] dci_viol,
    output reg  [2:0]  dci_warn,
    output reg         dci_done,
    output reg         dci_is4k
);
    localparam integer V_RSIZ = 0,  V_SIZE = 1,  V_ORIGIN = 2,  V_TILES = 3;
    localparam integer V_NCOMP = 4, V_DEPTH = 5, V_SUBSAMP = 6, V_SCOD = 7;
    localparam integer V_PROG = 8,  V_LAYERS = 9, V_LEVELS = 10, V_CBLK = 11;
    localparam integer V_CBSTYLE = 12, V_PRECINCT = 13, V_HDRPOS = 14, V_RGN = 15;
    localparam integer V_PPMPPT = 16, V_POC = 17, V_NOTLM = 18, V_TLM = 19;
    localparam integer V_TILEPARTS = 20, V_TPCONTENT = 21, V_FRAMESIZE = 22;
    localparam integer V_COMPSIZE = 23, V_ERRPROT = 24, V_STRUCT = 25;
    localparam integer W_53 = 0, W_TNSOT0 = 1, W_TLMST0 = 2;

    localparam [3:0] S_SOC0 = 4'd0,  S_SOC1 = 4'd1,  S_MFF  = 4'd2,  S_MCODE = 4'd3;
    localparam [3:0] S_LENH = 4'd4,  S_LENL = 4'd5,  S_SEG  = 4'd6,  S_SEGE  = 4'd7;
    localparam [3:0] S_BODY = 4'd8,  S_STOP = 4'd9,  S_FIN  = 4'd10, S_DONE  = 4'd11;

    localparam [2:0] K_SKIP = 3'd0, K_SIZ = 3'd1, K_COD = 3'd2, K_COC = 3'd3;
    localparam [2:0] K_POC  = 3'd4, K_TLM = 3'd5, K_SOT = 3'd6;

    reg [3:0]  state;
    reg [7:0]  code;
    reg [2:0]  kind;
    reg        tph;
    reg        tp_on;       // counting tile-part header bytes (SOT .. SOD)
    reg        first_seg;
    reg [7:0]  len_hi;
    reg [15:0] pay, idx;
    reg [23:0] sh;
    reg [31:0] fc;          // frame bytes before the current one
    reg [31:0] frame;
    reg [31:0] tp_cnt;      // bytes of the current tile-part before the current one
    reg [31:0] rem;

    // SIZ
    reg        siz, siz_long, is4k;
    reg [31:0] xs, ys, xt, yt;
    reg [1:0]  cj;
    // COD / COC
    reg        cod, qcd, cod_long;
    reg        scod_p;
    reg [2:0]  sp_base;     // 5 for COD, 2 for COC
    reg [7:0]  cur_nl;
    reg [7:0]  cod_nl;
    reg        prec_over;
    reg        coc_any, coc_diff;
    reg [7:0]  coc_nl0;
    // POC
    reg [3:0]  poc_main, poc_tph;
    reg [15:0] poc_len;
    reg [7:0]  poc_b [0:13];
    // TLM
    reg        tlm_seen;
    reg [7:0]  tlm_z;
    reg [1:0]  tlm_st;
    reg        tlm_sp;
    reg        tlm_skip;
    reg [2:0]  eb;
    reg [39:0] eacc;
    reg [4:0]  tl_n;
    reg [15:0] tlm_t [0:7];
    reg [31:0] tlm_p [0:7];
    // SOT / tile-parts
    reg [15:0] isot;
    reg [31:0] psot;
    reg [7:0]  tpsot, tnsot;
    reg [3:0]  ntp;
    reg [31:0] psot_a [0:7];
    reg [31:0] end_a  [0:7];
    reg [31:0] cum_end;
    reg        eoc;
    // Tier-2 side
    reg [31:0] rd_cnt;

    wire [31:0] w32    = {sh, s_data};
    wire [15:0] seglen = {len_hi, s_data};
    wire [15:0] sp_i   = idx - {13'd0, sp_base};     // SPcod / SPcoc byte index
    wire [3:0]  nexp   = is4k ? 4'd6 : 4'd3;
    wire [2:0]  esz    = {1'b0, tlm_st} + (tlm_sp ? 3'd4 : 3'd2);
    wire [31:0] hdr    = tp_cnt + 32'd1;               // tile-part header bytes incl. SOD

    // ---------------------------------------------------------- final rules
    reg [25:0] fin_v;
    integer    k;
    always @* begin
        fin_v = 26'd0;
        if (!(siz && cod && qcd && ntp != 4'd0 && eoc)) fin_v[V_STRUCT] = 1'b1;
        if (coc_any && (coc_diff || coc_nl0 != cod_nl)) fin_v[V_LEVELS] = 1'b1;
        if (ntp != nexp) fin_v[V_TILEPARTS] = 1'b1;
        if (!is4k) begin
            if (poc_main != 4'd0 || poc_tph != 4'd0) fin_v[V_POC] = 1'b1;
        end else if (poc_main != 4'd1 || poc_tph != 4'd0 || poc_len != 16'd14) begin
            fin_v[V_POC] = 1'b1;
        end else if (poc_b[0] != 8'd0 || poc_b[1] != 8'd0 || poc_b[2] != 8'd0 ||
                     poc_b[3] != 8'd1 || poc_b[4] != cod_nl || poc_b[5] != 8'd3 ||
                     poc_b[6] != 8'd4 || poc_b[7] != cod_nl || poc_b[8] != 8'd0 ||
                     poc_b[9] != 8'd0 || poc_b[10] != 8'd1 || poc_b[11] != cod_nl + 8'd1 ||
                     poc_b[12] != 8'd3 || poc_b[13] != 8'd4) begin
            fin_v[V_POC] = 1'b1;
        end
        if (!tlm_seen) begin
            fin_v[V_NOTLM] = 1'b1;
        end else begin
            if (tl_n > 5'd8 || tl_n != {1'b0, ntp}) fin_v[V_TLM] = 1'b1;
            for (k = 0; k < 8; k = k + 1)
                if (k < tl_n && k < ntp)
                    if (tlm_t[k] != 16'd0 || tlm_p[k] != psot_a[k]) fin_v[V_TLM] = 1'b1;
        end
        if (frame > lim_frame) fin_v[V_FRAMESIZE] = 1'b1;
        for (k = 0; k < 3; k = k + 1)
            if (k < ntp && psot_a[k] > lim_comp) fin_v[V_COMPSIZE] = 1'b1;
    end

    // tile-part that holds Tier-2 byte rd_cnt (tile-part body ends end_a)
    reg [3:0] tp_of;
    always @* begin
        tp_of = 4'd0;
        for (k = 0; k < 8; k = k + 1)
            if (k < ntp && end_a[k] <= rd_cnt) tp_of = tp_of + 4'd1;
    end
    wire [3:0] tp_exp = {2'd0, pkt_comp} + ((is4k && {5'd0, pkt_res} == cod_nl) ? 4'd3 : 4'd0);

    // the tile-part content is only judged on a frame whose structure is sound
    reg [25:0] viol;
    assign dci_viol = viol & ~({25'd0, viol[V_STRUCT] | t2_err} << V_TPCONTENT);

    reg [25:0] v;   // bits set this cycle (blocking, local)
    reg [2:0]  w;
    reg        stop, fin;

    /* verilator lint_off BLKSEQ */
    always @(posedge clk) begin
        if (rst) begin
            state <= S_SOC0; code <= 8'd0; kind <= K_SKIP; tph <= 1'b0; tp_on <= 1'b0;
            first_seg <= 1'b1;
            len_hi <= 8'd0; pay <= 16'd0; idx <= 16'd0; sh <= 24'd0;
            fc <= 32'd0; frame <= 32'd0; tp_cnt <= 32'd0; rem <= 32'd0;
            siz <= 1'b0; siz_long <= 1'b0; is4k <= 1'b0;
            xs <= 32'd0; ys <= 32'd0; xt <= 32'd0; yt <= 32'd0; cj <= 2'd0;
            cod <= 1'b0; qcd <= 1'b0; cod_long <= 1'b0; scod_p <= 1'b0; sp_base <= 3'd5;
            cur_nl <= 8'd0; cod_nl <= 8'd0; prec_over <= 1'b0;
            coc_any <= 1'b0; coc_diff <= 1'b0; coc_nl0 <= 8'd0;
            poc_main <= 4'd0; poc_tph <= 4'd0; poc_len <= 16'd0;
            tlm_seen <= 1'b0; tlm_z <= 8'd0; tlm_st <= 2'd0; tlm_sp <= 1'b0; tlm_skip <= 1'b0;
            eb <= 3'd0; eacc <= 40'd0; tl_n <= 5'd0;
            isot <= 16'd0; psot <= 32'd0; tpsot <= 8'd0; tnsot <= 8'd0; ntp <= 4'd0;
            cum_end <= 32'd0; eoc <= 1'b0; rd_cnt <= 32'd0;
            viol <= 26'd0; dci_warn <= 3'd0; dci_done <= 1'b0; dci_is4k <= 1'b0;
            for (k = 0; k < 14; k = k + 1) poc_b[k] <= 8'd0;
            for (k = 0; k < 8; k = k + 1) begin
                tlm_t[k] <= 16'd0; tlm_p[k] <= 32'd0; psot_a[k] <= 32'd0; end_a[k] <= 32'hFFFF_FFFF;
            end
        end else begin
            v = 26'd0; w = 3'd0; stop = 1'b0; fin = 1'b0;

            // ------------------------------------------- Tier-2 packet placement
            if (t_take) rd_cnt <= rd_cnt + 32'd1;
            if (pkt_start && tp_of != tp_exp) v[V_TPCONTENT] = 1'b1;

            if (s_acc && state != S_FIN && state != S_DONE) begin
                fc <= fc + 32'd1;
                if (tp_on) tp_cnt <= tp_cnt + 32'd1;
            end

            case (state)
            S_SOC0: if (s_acc) begin
                if (s_data != 8'hFF) stop = 1'b1; else state <= S_SOC1;
            end
            S_SOC1: if (s_acc) begin
                if (s_data != 8'h4F) stop = 1'b1; else state <= S_MFF;
            end
            S_MFF: if (s_acc) begin
                if (s_data != 8'hFF) stop = 1'b1; else state <= S_MCODE;
            end
            S_MCODE: if (s_acc) begin
                code <= s_data;
                if (s_data == 8'hD9 && !tph) begin
                    eoc   <= 1'b1;
                    frame <= fc + 32'd1;
                    fin   = 1'b1;
                end else if (s_data == 8'h93) begin
                    if (!tph) begin
                        stop = 1'b1;
                    end else begin
                        tph   <= 1'b0;
                        tp_on <= 1'b0;
                        if (psot == 32'd0) begin
                            state <= S_STOP;           // tile data up to the end
                        end else if (psot < hdr) begin
                            stop = 1'b1;
                        end else begin
                            if (ntp != 4'd0 && ntp <= 4'd8)
                                end_a[3'(ntp - 4'd1)] <= cum_end + (psot - hdr);
                            cum_end <= cum_end + (psot - hdr);
                            rem     <= psot - hdr;
                            state   <= (psot == hdr) ? S_MFF : S_BODY;
                        end
                    end
                end else begin
                    if (s_data == 8'h90) begin                // FF 90 of this SOT
                        tp_cnt <= 32'd2;
                        tp_on  <= 1'b1;
                    end
                    state <= S_LENH;
                end
            end
            S_LENH: if (s_acc) begin
                len_hi <= s_data;
                state  <= S_LENL;
            end
            S_LENL: if (s_acc) begin
                if (seglen < 16'd2) begin
                    stop = 1'b1;
                end else begin
                    pay   <= seglen - 16'd2;
                    idx   <= 16'd0;
                    cj    <= 2'd0;
                    eb    <= 3'd0;
                    eacc  <= 40'd0;
                    state <= (seglen == 16'd2) ? S_SEGE : S_SEG;
                    first_seg <= 1'b0;
                    kind  <= K_SKIP;
                    // marker classification (segment accepted)
                    if (code == 8'h51) begin
                        if (!first_seg || tph) v[V_STRUCT] = 1'b1;
                        kind     <= K_SIZ;
                        siz_long <= (seglen >= 16'd38);
                        if (seglen >= 16'd38) siz <= 1'b1;
                    end else begin
                        if (first_seg) v[V_STRUCT] = 1'b1;
                        if (tph && (code == 8'h52 || code == 8'h53 || code == 8'h5C || code == 8'h5D)) begin
                            v[V_HDRPOS] = 1'b1;
                        end else begin
                            case (code)
                            8'h52: begin
                                kind <= K_COD; sp_base <= 3'd5;
                                cod_long <= (seglen >= 16'd12);
                                if (seglen >= 16'd12) cod <= 1'b1;
                                else v[V_STRUCT] = 1'b1;
                            end
                            8'h53: begin
                                kind <= K_COC; sp_base <= 3'd2;
                                cod_long <= (seglen >= 16'd9);
                                if (seglen < 16'd9) v[V_STRUCT] = 1'b1;
                            end
                            8'h5C: qcd <= 1'b1;
                            8'h5E: v[V_RGN] = 1'b1;
                            8'h60, 8'h61: v[V_PPMPPT] = 1'b1;
                            8'h66, 8'h67, 8'h68, 8'h69: v[V_ERRPROT] = 1'b1;
                            8'h5F: begin
                                if (tph) begin
                                    if (poc_tph != 4'd15) poc_tph <= poc_tph + 4'd1;
                                end else begin
                                    if (poc_main == 4'd0) begin
                                        kind    <= K_POC;
                                        poc_len <= seglen - 16'd2;
                                    end
                                    if (poc_main != 4'd15) poc_main <= poc_main + 4'd1;
                                end
                            end
                            8'h55: begin
                                if (tph) begin
                                    v[V_STRUCT] = 1'b1;
                                end else if (seglen < 16'd4) begin
                                    v[V_STRUCT] = 1'b1;
                                end else begin
                                    kind     <= K_TLM;
                                    tlm_seen <= 1'b1;
                                end
                            end
                            8'h90: begin
                                kind <= K_SOT;
                                if (tph) v[V_STRUCT] = 1'b1;
                            end
                            default: ;
                            endcase
                        end
                    end
                end
            end
            S_SEG: if (s_acc) begin
                sh  <= w32[23:0];
                idx <= idx + 16'd1;
                if (idx == pay - 16'd1) state <= S_SEGE;
                case (kind)
                K_SIZ: if (siz_long) begin
                    case (idx)
                    16'd1: begin
                        is4k     <= (w32[15:0] == 16'd4);
                        dci_is4k <= (w32[15:0] == 16'd4);
                        if (w32[15:0] != 16'd3 && w32[15:0] != 16'd4) v[V_RSIZ] = 1'b1;
                    end
                    16'd5: xs <= w32;
                    16'd9: begin
                        ys <= w32;
                        if (xs == 32'd0 || w32 == 32'd0 ||
                            xs > (is4k ? 32'd4096 : 32'd2048) ||
                            w32 > (is4k ? 32'd2160 : 32'd1080)) v[V_SIZE] = 1'b1;
                    end
                    16'd13, 16'd17, 16'd29, 16'd33: if (w32 != 32'd0) v[V_ORIGIN] = 1'b1;
                    16'd21: xt <= w32;
                    16'd25: yt <= w32;
                    default: ;
                    endcase
                    if (idx == 16'd29 && ({1'b0, xt} + {1'b0, w32}) < {1'b0, xs}) v[V_TILES] = 1'b1;
                    if (idx == 16'd33 && ({1'b0, yt} + {1'b0, w32}) < {1'b0, ys}) v[V_TILES] = 1'b1;
                    if (idx == 16'd35) begin
                        if (w32[15:0] != 16'd3) v[V_NCOMP] = 1'b1;
                        if ({16'd0, pay} != 32'd36 + 32'd3 * {16'd0, w32[15:0]}) v[V_STRUCT] = 1'b1;
                    end
                    if (idx >= 16'd36) begin
                        if (cj == 2'd0) begin
                            if (s_data != 8'h0B) v[V_DEPTH] = 1'b1;
                        end else if (s_data != 8'd1) begin
                            v[V_SUBSAMP] = 1'b1;
                        end
                        cj <= (cj == 2'd2) ? 2'd0 : cj + 2'd1;
                    end
                end
                K_COD, K_COC: if (cod_long) begin
                    // COD: Scod prog layers(2) MCT | SPcod; COC: Ccoc Scoc | SPcoc
                    if ((kind == K_COD && idx == 16'd0) || (kind == K_COC && idx == 16'd1)) begin
                        scod_p    <= s_data[0];
                        prec_over <= 1'b0;
                        if (s_data[7:3] != 5'd0 || !s_data[0]) v[V_SCOD] = 1'b1;
                    end
                    if (kind == K_COD && idx == 16'd1 && s_data != 8'd4) v[V_PROG] = 1'b1;
                    if (kind == K_COD && idx == 16'd3 && w32[15:0] != 16'd1) v[V_LAYERS] = 1'b1;
                    if (idx >= {13'd0, sp_base}) begin
                        case (sp_i)
                        16'd0: begin
                            cur_nl <= s_data;
                            if (is4k ? (s_data < 8'd1 || s_data > 8'd6) : (s_data > 8'd5))
                                v[V_LEVELS] = 1'b1;
                            if (kind == K_COD) begin
                                cod_nl <= s_data;
                            end else begin
                                if (coc_any && s_data != coc_nl0) coc_diff <= 1'b1;
                                if (!coc_any) coc_nl0 <= s_data;
                                coc_any <= 1'b1;
                            end
                        end
                        16'd1, 16'd2: if (s_data != 8'd3) v[V_CBLK] = 1'b1;
                        16'd3: if (s_data != 8'd0) v[V_CBSTYLE] = 1'b1;
                        16'd4: begin
                            if (s_data == 8'd1) w[W_53] = 1'b1;
                            else if (s_data > 8'd1) v[V_STRUCT] = 1'b1;
                        end
                        default: begin                      // precinct size, r = sp_i - 5
                            if (!scod_p) begin
                                v[V_STRUCT] = 1'b1;
                            end else if (sp_i - 16'd5 > {8'd0, cur_nl}) begin
                                if (!prec_over) v[V_STRUCT] = 1'b1;
                                prec_over <= 1'b1;
                            end else if (!prec_over &&
                                         s_data != ((sp_i == 16'd5) ? 8'h77 : 8'h88)) begin
                                v[V_PRECINCT] = 1'b1;
                            end
                        end
                        endcase
                    end
                end
                K_POC: if (idx < 16'd14) poc_b[idx[3:0]] <= s_data;
                K_TLM: begin
                    if (idx == 16'd0) begin
                        if (s_data != tlm_z) v[V_TLM] = 1'b1;
                        tlm_z <= tlm_z + 8'd1;
                    end else if (idx == 16'd1) begin
                        tlm_st   <= s_data[5:4];
                        tlm_sp   <= s_data[6];
                        tlm_skip <= (s_data[5:4] == 2'd3);
                        if (s_data[5:4] == 2'd3) v[V_TLM] = 1'b1;
                        if (s_data[5:4] == 2'd0) w[W_TLMST0] = 1'b1;
                    end else if (!tlm_skip) begin
                        eacc <= {eacc[31:0], s_data};
                        if (eb == esz - 3'd1) begin
                            eb <= 3'd0;
                            if (tl_n < 5'd8) begin
                                // Ptlm = last 2 or 4 bytes, Ttlm = the ST bytes before
                                tlm_p[tl_n[2:0]] <= tlm_sp ? {eacc[23:0], s_data} : {16'd0, eacc[7:0], s_data};
                                tlm_t[tl_n[2:0]] <= (tlm_st == 2'd0) ? 16'd0 :
                                    (tlm_st == 2'd1) ? {8'd0, tlm_sp ? eacc[31:24] : eacc[15:8]} :
                                                       (tlm_sp ? eacc[39:24] : eacc[23:8]);
                            end
                            if (tl_n != 5'd31) tl_n <= tl_n + 5'd1;
                        end else begin
                            eb <= eb + 3'd1;
                        end
                    end
                end
                K_SOT: begin
                    case (idx)
                    16'd1: isot  <= w32[15:0];
                    16'd5: psot  <= w32;
                    16'd6: tpsot <= s_data;
                    16'd7: tnsot <= s_data;
                    default: ;
                    endcase
                end
                default: ;
                endcase
            end
            S_SEGE: begin
                state <= S_MFF;
                case (kind)
                K_COD, K_COC: if (cod_long) begin
                    if (scod_p) begin
                        if (pay - {13'd0, sp_base} - 16'd5 < {8'd0, cur_nl} + 16'd1) v[V_STRUCT] = 1'b1;
                    end else begin
                        v[V_PRECINCT] = 1'b1;
                    end
                end
                K_TLM: if (!tlm_skip && eb != 3'd0) v[V_TLM] = 1'b1;
                K_SOT: begin
                    if (pay != 16'd8) begin
                        v[V_STRUCT] = 1'b1;
                        stop = 1'b1;
                    end else begin
                        if (isot != 16'd0 || tpsot != {4'd0, ntp}) v[V_TILEPARTS] = 1'b1;
                        if (tnsot == 8'd0) w[W_TNSOT0] = 1'b1;
                        else if (tnsot != {4'd0, nexp}) v[V_TILEPARTS] = 1'b1;
                        if (psot == 32'd0) v[V_STRUCT] = 1'b1;
                        if (ntp < 4'd8) psot_a[ntp[2:0]] <= psot;
                        if (ntp != 4'd15) ntp <= ntp + 4'd1;
                        tph <= 1'b1;
                    end
                end
                default: ;
                endcase
                // a byte may arrive in this cycle (the front end drains its
                // input after an error): it is the next marker's FF
                if (s_acc && !stop) begin
                    if (s_data != 8'hFF) stop = 1'b1;
                    else state <= S_MCODE;
                end
            end
            S_BODY: if (s_acc) begin
                rem <= rem - 32'd1;
                if (rem == 32'd1) state <= S_MFF;
            end
            S_FIN: begin
                v = v | fin_v;
                dci_done <= 1'b1;
                state    <= S_DONE;
            end
            default: ;   // S_STOP: wait for the last byte; S_DONE: ignore the rest
            endcase

            if (stop) begin
                v[V_STRUCT] = 1'b1;
                state <= S_STOP;
            end
            // the stream ends: on EOC, or on the last byte without EOC
            if (fin) begin
                state <= S_FIN;
            end else if (s_acc && s_last && state != S_FIN && state != S_DONE) begin
                v[V_STRUCT] = 1'b1;          // no EOC
                frame <= fc + 32'd1;
                state <= S_FIN;
            end

            viol     <= viol | v;
            dci_warn <= dci_warn | w;
        end
    end
    /* verilator lint_on BLKSEQ */
endmodule

`default_nettype wire
