`default_nettype none

// JPEG 2000 codestream parser (main header + tile-part headers).
//
// Input: the raw codestream, one byte per beat (SOC ... EOC).
// Output: the decoded coding parameters (cfg_*, valid from the first SOT on)
// and the concatenated tile-part bodies of tile 0 as a byte stream for
// tier2_packet_parser. tile_eoc rises once EOC is seen; together with
// !tile_valid it tells the consumer that no more tile bytes will come.
//
// Supported profile (anything else fails closed with err_code, review v1.0 4.2):
//   SIZ   one tile covering the image, all offsets 0, 1..NCOMP components,
//         no subsampling, precision 1..16 bits, width/height <= MAXDIM
//   COD   1 quality layer, MCT 0 or 1 (1 needs three components), NL <= 6,
//         32x32 code-blocks, code-block style 0, SOP/EPH allowed (Scod bits
//         1/2, passed on as cfg_sop/cfg_eph; tier2_packet_parser skips them),
//         progression 0..4,
//         precincts default or given per resolution with PPx/PPy >= 5 at
//         r = 0 and >= 6 above (a precinct holds whole 32x32 code-blocks in
//         every subband; DCI uses 7 at r = 0 and 8 above)
//   QCD   no quantization (0), scalar derived (1) or scalar expounded (2)
//   POC   one segment, in the main header or the first tile-part header, at
//         most NPOC entries whose resolution/component ranges cover every
//         (r, c) pair exactly once (DCI 4K: two CPRL entries)
//   SOT   tile 0 only, Psot != 0; several tile-parts are concatenated
//   skipped: COM, TLM, PLM, CRG, CAP, CPF (main header); COM, PLT (tile-part)
//   rejected: COC, QCC, RGN, PPM, PPT, tile-part COD/QCD, unknown markers
//
// Progression list for tier2_packet_parser: cfg_poc holds cfg_npoc entries
// {prog[2:0], ce[1:0], cs[1:0], re[2:0], rs[2:0]} (values clamped: rs, re to
// 7, cs, ce to 3; an entry with LYEpoc = 0 is made empty). Without POC it is
// the one COD progression over all resolutions and components. The
// parameters (cfg_valid) are checked and published at the first SOD, after
// the first tile-part header, which may still carry the POC.
//
// Subband exponents/mantissas are given per subband index b (0 = LL, then
// 3*(r-1)+orient for resolution r = 1..NL, orient 1 HL, 2 LH, 3 HH). For the
// derived style they are expanded here (expn_b = e0 - nl + nb).
//
// err_code: 1 no SOC, 2 marker expected, 3 bad segment length, 4 unsupported
// main-header marker, 5 SIZ outside profile, 6 COD outside profile, 7 bad QCD,
// 8 SOT before SIZ/COD/QCD, 9 bad SOT/Psot, 10 stream ended before EOC,
// 11 unsupported tile-part header marker, 12 EOC before any tile data,
// 13 POC outside profile (length, more than NPOC entries, bad order, overlap
// or (r, c) pairs not covered, second POC or POC after tile data).
module codestream_parser #(
    parameter integer NCOMP  = 3,
    parameter integer MAXDIM = 8192,
    parameter integer NPOC   = 8
) (
    input  wire                 clk,
    input  wire                 rst,

    input  wire [7:0]           s_data,
    input  wire                 s_valid,
    output wire                 s_ready,
    input  wire                 s_last,

    output reg                  cfg_valid,
    output reg  [15:0]          cfg_width,
    output reg  [15:0]          cfg_height,
    output reg  [1:0]           cfg_ncomp,
    output wire [NCOMP*5-1:0]   cfg_prec,      // bits per sample, 1..16
    output wire [NCOMP-1:0]     cfg_signed,
    output reg  [2:0]           cfg_nl,
    output reg  [2:0]           cfg_prog,
    output reg  [2:0]           cfg_guard,
    output reg                  cfg_rev,       // 1 = 5/3 reversible, 0 = 9/7
    output reg                  cfg_mct,       // 1 = inverse ICT (9/7) / RCT (5/3)
    output reg                  cfg_sop,       // Scod bit 1: packets may start with SOP
    output reg                  cfg_eph,       // Scod bit 2: packet headers end with EPH
    output wire [7*8-1:0]       cfg_pp,        // {PPy, PPx} per resolution
    output reg  [3:0]           cfg_npoc,
    output wire [NPOC*13-1:0]   cfg_poc,
    output wire [19*5-1:0]      cfg_expn,
    output wire [19*11-1:0]     cfg_mant,

    output reg  [7:0]           tile_data,
    output reg                  tile_valid,
    input  wire                 tile_ready,
    output reg                  tile_eoc,

    output reg                  done,
    output reg                  error,
    output reg  [7:0]           err_code
);
    localparam integer CIW = (NCOMP > 1) ? $clog2(NCOMP) : 1;

    localparam [3:0] S_SOC0  = 4'd0;
    localparam [3:0] S_SOC1  = 4'd1;
    localparam [3:0] S_MFF   = 4'd2;
    localparam [3:0] S_MCODE = 4'd3;
    localparam [3:0] S_LENH  = 4'd4;
    localparam [3:0] S_LENL  = 4'd5;
    localparam [3:0] S_SEG   = 4'd6;
    localparam [3:0] S_SEGE  = 4'd7;
    localparam [3:0] S_CFG   = 4'd8;
    localparam [3:0] S_TILE  = 4'd9;
    localparam [3:0] S_DONE  = 4'd10;
    localparam [3:0] S_ERR   = 4'd11;
    localparam [3:0] S_POCK  = 4'd12;

    // segment kinds
    localparam [2:0] K_SKIP = 3'd0;
    localparam [2:0] K_SIZ  = 3'd1;
    localparam [2:0] K_COD  = 3'd2;
    localparam [2:0] K_QCD  = 3'd3;
    localparam [2:0] K_SOT  = 3'd4;
    localparam [2:0] K_POC  = 3'd5;

    reg [3:0]  state;
    reg [2:0]  kind;
    reg        in_tph;        // after SOT, before SOD (tile-part header markers)
    reg        cnt_on;        // counting tile-part bytes (SOT .. SOD)
    reg        seen_tile;     // at least one tile-part body seen
    reg [7:0]  len_hi;
    reg [15:0] pay;           // payload bytes of the current segment
    reg [15:0] idx;           // payload byte index
    reg [23:0] sh;            // previous three payload bytes
    reg [31:0] tp_cnt;        // bytes of the current tile-part counted from SOT
    reg [31:0] psot;
    reg [31:0] remain;

    reg        have_siz, have_cod, have_qcd;
    reg        scod_prec;
    reg [4:0]  qstyle;
    reg [4:0]  qcnt;
    reg [4:0]  ci;            // SIZ component counter
    reg [1:0]  cj;            // SIZ byte within component
    reg [4:0]  cb;            // CFG band counter
    reg [2:0]  cr;            // CFG resolution of band cb

    reg [4:0]  prec_a [0:NCOMP-1];
    reg        sgn_a  [0:NCOMP-1];
    reg [4:0]  expn_a [0:18];
    reg [10:0] mant_a [0:18];
    reg [7:0]  pp_a   [0:6];

    // POC
    reg        have_poc;
    reg [3:0]  npoc_raw;      // entries read
    reg [2:0]  pj;            // byte within entry
    reg [2:0]  po_rs [0:NPOC-1];
    reg [2:0]  po_re [0:NPOC-1];
    reg [1:0]  po_cs [0:NPOC-1];
    reg [1:0]  po_ce [0:NPOC-1];
    reg [2:0]  po_pr [0:NPOC-1];
    reg        po_ly [0:NPOC-1];   // LYEpoc != 0
    reg [3:0]  pk;            // coverage check index
    reg [27:0] cov;           // covered (r, c) pairs, bit 4*r + c
    reg [3:0]  after_cfg;     // state after the parameter check (at SOD)
    reg [31:0] after_rem;
    genvar g;
    generate
        for (g = 0; g < NCOMP; g = g + 1) begin : g_comp
            assign cfg_prec[g*5 +: 5] = prec_a[g];
            assign cfg_signed[g]      = sgn_a[g];
        end
        for (g = 0; g < 19; g = g + 1) begin : g_band
            assign cfg_expn[g*5 +: 5]   = expn_a[g];
            assign cfg_mant[g*11 +: 11] = mant_a[g];
        end
        for (g = 0; g < 7; g = g + 1) begin : g_pp
            assign cfg_pp[g*8 +: 8] = pp_a[g];
        end
        for (g = 0; g < NPOC; g = g + 1) begin : g_poc
            // entry 0 without POC: the COD progression over everything
            assign cfg_poc[g*13 +: 13] = (!have_poc && g == 0) ?
                {cfg_prog, 2'd3, 2'd0, 3'd7, 3'd0} :
                {po_pr[g], po_ce[g], po_cs[g], po_ly[g] ? po_re[g] : 3'd0, po_rs[g]};
        end
    endgenerate

    wire        acc = s_valid && s_ready;
    wire [31:0] w32 = {sh, s_data};
    wire [15:0] seglen = {len_hi, s_data};
    wire [6:0]  nbands = {4'd0, cfg_nl} * 7'd3 + 7'd1;
    wire [4:0]  rm1 = {2'd0, cr} - 5'd1;

    // (r, c) pairs of POC entry pk, clamped to NL + 1 and the component count
    reg [27:0] pmask;
    integer    pr_i, pc_i;
    always @* begin
        pmask = 28'd0;
        for (pr_i = 0; pr_i < 7; pr_i = pr_i + 1)
            for (pc_i = 0; pc_i < 4; pc_i = pc_i + 1)
                if (po_ly[pk[$clog2(NPOC)-1:0]] &&
                    pr_i >= {29'd0, po_rs[pk[$clog2(NPOC)-1:0]]} &&
                    pr_i <  {29'd0, po_re[pk[$clog2(NPOC)-1:0]]} &&
                    pr_i <= {29'd0, cfg_nl} &&
                    pc_i >= {30'd0, po_cs[pk[$clog2(NPOC)-1:0]]} &&
                    pc_i <  {30'd0, po_ce[pk[$clog2(NPOC)-1:0]]} &&
                    pc_i <  {30'd0, cfg_ncomp})
                    pmask[pr_i*4 + pc_i] = 1'b1;
    end
    reg [27:0] full_mask;
    always @* begin
        full_mask = 28'd0;
        for (pr_i = 0; pr_i < 7; pr_i = pr_i + 1)
            for (pc_i = 0; pc_i < 4; pc_i = pc_i + 1)
                if (pr_i <= {29'd0, cfg_nl} && pc_i < {30'd0, cfg_ncomp})
                    full_mask[pr_i*4 + pc_i] = 1'b1;
    end
    assign s_ready = (state == S_SOC0) || (state == S_SOC1) || (state == S_MFF) ||
                     (state == S_MCODE) || (state == S_LENH) || (state == S_LENL) ||
                     (state == S_SEG) || (state == S_DONE) ||
                     (state == S_TILE && (!tile_valid || tile_ready));

    integer i;
    reg     bad;   // per-cycle error flag (blocking, local to the process)

    /* verilator lint_off BLKSEQ */

    always @(posedge clk) begin
        if (rst) begin
            state      <= S_SOC0;
            kind       <= K_SKIP;
            in_tph     <= 1'b0;
            cnt_on     <= 1'b0;
            seen_tile  <= 1'b0;
            len_hi     <= 8'd0;
            pay        <= 16'd0;
            idx        <= 16'd0;
            sh         <= 24'd0;
            tp_cnt     <= 32'd0;
            psot       <= 32'd0;
            remain     <= 32'd0;
            have_siz   <= 1'b0;
            have_cod   <= 1'b0;
            have_qcd   <= 1'b0;
            scod_prec  <= 1'b0;
            qstyle     <= 5'd0;
            qcnt       <= 5'd0;
            ci         <= 5'd0;
            cj         <= 2'd0;
            cb         <= 5'd0;
            cr         <= 3'd0;
            cfg_valid  <= 1'b0;
            cfg_width  <= 16'd0;
            cfg_height <= 16'd0;
            cfg_ncomp  <= 2'd0;
            cfg_nl     <= 3'd0;
            cfg_prog   <= 3'd0;
            cfg_guard  <= 3'd0;
            cfg_rev    <= 1'b0;
            cfg_mct    <= 1'b0;
            cfg_sop    <= 1'b0;
            cfg_eph    <= 1'b0;
            cfg_npoc   <= 4'd1;
            have_poc   <= 1'b0;
            npoc_raw   <= 4'd0;
            pj         <= 3'd0;
            pk         <= 4'd0;
            cov        <= 28'd0;
            after_cfg  <= S_MFF;
            after_rem  <= 32'd0;
            tile_data  <= 8'd0;
            tile_valid <= 1'b0;
            tile_eoc   <= 1'b0;
            done       <= 1'b0;
            error      <= 1'b0;
            err_code   <= 8'd0;
            for (i = 0; i < NCOMP; i = i + 1) begin
                prec_a[i] <= 5'd0;
                sgn_a[i]  <= 1'b0;
            end
            for (i = 0; i < 19; i = i + 1) begin
                expn_a[i] <= 5'd0;
                mant_a[i] <= 11'd0;
            end
            for (i = 0; i < 7; i = i + 1)
                pp_a[i] <= 8'hFF;
            for (i = 0; i < NPOC; i = i + 1) begin
                po_rs[i] <= 3'd0; po_re[i] <= 3'd0; po_cs[i] <= 2'd0;
                po_ce[i] <= 2'd0; po_pr[i] <= 3'd0; po_ly[i] <= 1'b0;
            end
        end else begin
            bad = 1'b0;
            if (tile_valid && tile_ready)
                tile_valid <= 1'b0;
            if (acc && cnt_on)
                tp_cnt <= tp_cnt + 32'd1;

            case (state)
            S_SOC0: if (acc) begin
                if (s_data != 8'hFF) bad = 1'b1; else state <= S_SOC1;
                if (bad) err_code <= 8'd1;
            end
            S_SOC1: if (acc) begin
                if (s_data != 8'h4F) bad = 1'b1; else state <= S_MFF;
                if (bad) err_code <= 8'd1;
            end
            S_MFF: if (acc) begin
                if (s_data != 8'hFF) bad = 1'b1; else state <= S_MCODE;
                if (bad) err_code <= 8'd2;
            end
            S_MCODE: if (acc) begin
                kind  <= K_SKIP;
                state <= S_LENH;
                if (in_tph) begin
                    // tile-part header
                    case (s_data)
                    8'h93: begin    // SOD
                        in_tph <= 1'b0;
                        cnt_on <= 1'b0;
                        if (psot < tp_cnt + 32'd1) begin
                            bad = 1'b1;
                            err_code <= 8'd9;
                        end else begin
                            if (psot == tp_cnt + 32'd1) begin
                                after_cfg <= S_MFF;      // empty tile-part
                            end else begin
                                after_cfg <= S_TILE;
                                after_rem <= psot - tp_cnt - 32'd1;
                                seen_tile <= 1'b1;
                            end
                            // check and publish the parameters at the first SOD
                            state <= cfg_valid ? S_CFG : S_POCK;
                            cb    <= 5'd0;
                            cr    <= 3'd0;
                            pk    <= 4'd0;
                            cov   <= 28'd0;
                        end
                    end
                    8'h5F: begin    // POC, first tile-part header only
                        kind <= K_POC;
                        if (have_poc || cfg_valid) begin
                            bad = 1'b1;
                            err_code <= 8'd13;
                        end
                    end
                    8'h64, 8'h58: ;                 // COM, PLT: skip
                    default: begin bad = 1'b1; err_code <= 8'd11; end
                    endcase
                end else begin
                    case (s_data)
                    8'h51: begin kind <= K_SIZ; bad = have_siz || cfg_valid; end
                    8'h52: begin kind <= K_COD; bad = have_cod || cfg_valid; end
                    8'h5C: begin kind <= K_QCD; bad = have_qcd || cfg_valid; end
                    8'h5F: begin kind <= K_POC; bad = have_poc; end
                    // COM, TLM, PLM, CRG, CAP, CPF: skipped in the main header only
                    8'h64, 8'h55, 8'h57, 8'h63, 8'h50, 8'h59: bad = cfg_valid;
                    8'h90: begin
                        kind   <= K_SOT;
                        cnt_on <= 1'b1;
                        tp_cnt <= 32'd2;
                        if (!cfg_valid && !(have_siz && have_cod && have_qcd)) begin
                            bad = 1'b1;
                            err_code <= 8'd8;
                        end
                    end
                    8'hD9: begin
                        if (!seen_tile) begin
                            bad = 1'b1;
                            err_code <= 8'd12;
                        end else begin
                            tile_eoc <= 1'b1;
                            done     <= 1'b1;
                            state    <= S_DONE;
                        end
                    end
                    default: bad = 1'b1;
                    endcase
                    if (bad && s_data != 8'h90 && s_data != 8'hD9)
                        err_code <= 8'd4;
                end
            end
            S_POCK: begin
                // POC: entries must cover every (r, c) pair exactly once
                if (!have_poc || pk == npoc_raw) begin
                    if (have_poc && cov != full_mask) begin
                        bad = 1'b1;
                        err_code <= 8'd13;
                    end else if (cfg_mct && cfg_ncomp != 2'd3) begin
                        bad = 1'b1;
                        err_code <= 8'd6;
                    end else begin
                        state <= S_CFG;
                    end
                end else begin
                    if ((pmask & cov) != 28'd0) begin
                        bad = 1'b1;
                        err_code <= 8'd13;
                    end
                    cov <= cov | pmask;
                    pk  <= pk + 4'd1;
                end
            end
            S_CFG: if (cfg_valid) begin
                state  <= after_cfg;
                remain <= after_rem;
            end else begin
                // validate QCD against COD, then expand the derived style
                if (cb == 5'd0) begin
                    if (qstyle == 5'd1 ? (qcnt != 5'd1) : ({2'd0, qcnt} != nbands))
                        bad = 1'b1;
                    cr <= 3'd1;
                end else begin
                    if (qstyle == 5'd1) begin
                        // expn_b = e0 - nl + nb = e0 - (r - 1)
                        if (expn_a[0] < rm1) bad = 1'b1;
                        expn_a[cb] <= expn_a[0] - rm1;
                        mant_a[cb] <= mant_a[0];
                    end
                    if (cb == 5'd3 || cb == 5'd6 || cb == 5'd9 ||
                        cb == 5'd12 || cb == 5'd15)
                        cr <= cr + 3'd1;
                end
                cb <= cb + 5'd1;
                if (bad) begin
                    err_code <= 8'd7;
                end else if (cb == 5'd18) begin
                    cfg_valid <= 1'b1;
                    cfg_npoc  <= have_poc ? npoc_raw : 4'd1;
                    state     <= after_cfg;
                    remain    <= after_rem;
                end
            end
            S_LENH: if (acc) begin
                len_hi <= s_data;
                state  <= S_LENL;
            end
            S_LENL: if (acc) begin
                if (seglen < 16'd2) begin
                    bad = 1'b1;
                    err_code <= 8'd3;
                end else begin
                    pay   <= seglen - 16'd2;
                    idx   <= 16'd0;
                    ci    <= 5'd0;
                    cj    <= 2'd0;
                    if (kind == K_QCD) qcnt <= 5'd0;
                    if (kind == K_POC) begin npoc_raw <= 4'd0; pj <= 3'd0; end
                    state <= (seglen == 16'd2) ? S_SEGE : S_SEG;
                end
            end
            S_SEG: if (acc) begin
                sh  <= w32[23:0];
                idx <= idx + 16'd1;
                if (idx == pay - 16'd1)
                    state <= S_SEGE;
                case (kind)
                K_SIZ: begin
                    case (idx)
                    16'd5: begin
                        bad = (w32 == 32'd0) || (w32 > MAXDIM);
                        cfg_width <= w32[15:0];
                    end
                    16'd9: begin
                        bad = (w32 == 32'd0) || (w32 > MAXDIM);
                        cfg_height <= w32[15:0];
                    end
                    16'd13, 16'd17, 16'd29, 16'd33: bad = (w32 != 32'd0);
                    16'd21: bad = (w32 < {16'd0, cfg_width});
                    16'd25: bad = (w32 < {16'd0, cfg_height});
                    16'd35: begin
                        bad = (w32[15:0] == 16'd0) || ({16'd0, w32[15:0]} > NCOMP);
                        cfg_ncomp <= w32[1:0];
                    end
                    default: if (idx >= 16'd36) begin
                        if ({27'd0, ci} >= NCOMP) begin
                            bad = 1'b1;
                        end else if (cj == 2'd0) begin
                            bad = (s_data[6:0] > 7'd15);
                            prec_a[ci[CIW-1:0]] <= s_data[4:0] + 5'd1;
                            sgn_a[ci[CIW-1:0]]  <= s_data[7];
                        end else begin
                            bad = (s_data != 8'd1);   // XRsiz/YRsiz must be 1
                        end
                        if (cj == 2'd2) begin
                            cj <= 2'd0;
                            ci <= ci + 5'd1;
                        end else begin
                            cj <= cj + 2'd1;
                        end
                    end
                    endcase
                    if (bad) err_code <= 8'd5;
                end
                K_COD: begin
                    case (idx)
                    16'd0: begin
                        scod_prec <= s_data[0];
                        cfg_sop   <= s_data[1];
                        cfg_eph   <= s_data[2];
                        bad = (s_data[7:3] != 5'd0);        // Scod bits 3..7 reserved
                        for (i = 0; i < 7; i = i + 1)
                            pp_a[i] <= 8'hFF;                // default precincts
                    end
                    16'd1: begin
                        bad = (s_data > 8'd4);
                        cfg_prog <= s_data[2:0];
                    end
                    16'd2: ;                                // layers, high byte
                    16'd3: bad = (w32[15:0] != 16'd1);      // quality layers
                    16'd4: begin                            // MCT
                        bad = (s_data > 8'd1);
                        cfg_mct <= s_data[0];
                    end
                    16'd5: begin
                        bad = (s_data > 8'd6);
                        cfg_nl <= s_data[2:0];
                    end
                    16'd6, 16'd7: bad = (s_data != 8'd3);   // 32x32 code-blocks
                    16'd8: bad = (s_data != 8'd0);          // code-block style 0
                    16'd9: begin
                        bad = (s_data > 8'd1);
                        cfg_rev <= s_data[0];
                    end
                    default: begin                          // precinct size, r = idx-10
                        if (idx - 16'd10 > {13'd0, cfg_nl}) begin
                            bad = 1'b1;
                        end else begin
                            // whole 32x32 code-blocks: PP >= 5 at r = 0, >= 6 above
                            bad = (s_data[3:0] < ((idx == 16'd10) ? 4'd5 : 4'd6)) ||
                                  (s_data[7:4] < ((idx == 16'd10) ? 4'd5 : 4'd6));
                            pp_a[idx[2:0] - 3'd2] <= s_data;
                        end
                    end
                    endcase
                    if (bad) err_code <= 8'd6;
                end
                K_QCD: begin
                    if (idx == 16'd0) begin
                        cfg_guard <= s_data[7:5];
                        qstyle    <= s_data[4:0];
                        bad = (s_data[4:0] > 5'd2);
                    end else if (qstyle == 5'd0) begin
                        if (qcnt > 5'd18) begin
                            bad = 1'b1;
                        end else begin
                            expn_a[qcnt] <= s_data[7:3];
                            mant_a[qcnt] <= 11'd0;
                            qcnt <= qcnt + 5'd1;
                        end
                    end else if (idx[0] == 1'b0) begin
                        if (qcnt > 5'd18) begin
                            bad = 1'b1;
                        end else begin
                            expn_a[qcnt] <= w32[15:11];
                            mant_a[qcnt] <= w32[10:0];
                            qcnt <= qcnt + 5'd1;
                        end
                    end
                    if (bad) err_code <= 8'd7;
                end
                K_POC: begin
                    // entry: RSpoc CSpoc LYEpoc(2) REpoc CEpoc Ppoc (Csiz < 257)
                    if (npoc_raw == 4'(NPOC)) begin
                        bad = 1'b1;
                    end else begin
                        case (pj)
                        3'd0: po_rs[npoc_raw[$clog2(NPOC)-1:0]] <= (s_data > 8'd7) ? 3'd7 : s_data[2:0];
                        3'd1: po_cs[npoc_raw[$clog2(NPOC)-1:0]] <= (s_data > 8'd3) ? 2'd3 : s_data[1:0];
                        3'd3: po_ly[npoc_raw[$clog2(NPOC)-1:0]] <= (w32[15:0] != 16'd0);
                        3'd4: po_re[npoc_raw[$clog2(NPOC)-1:0]] <= (s_data > 8'd7) ? 3'd7 : s_data[2:0];
                        3'd5: po_ce[npoc_raw[$clog2(NPOC)-1:0]] <=
                                  (s_data == 8'd0 || s_data > 8'd3) ? 2'd3 : s_data[1:0];
                        3'd6: begin
                            bad = (s_data > 8'd4);
                            po_pr[npoc_raw[$clog2(NPOC)-1:0]] <= s_data[2:0];
                        end
                        default: ;
                        endcase
                        if (pj == 3'd6) begin
                            pj       <= 3'd0;
                            npoc_raw <= npoc_raw + 4'd1;
                        end else begin
                            pj <= pj + 3'd1;
                        end
                    end
                    if (bad) err_code <= 8'd13;
                end
                K_SOT: begin
                    case (idx)
                    16'd1: bad = (w32[15:0] != 16'd0);      // Isot: tile 0 only
                    16'd5: begin
                        bad = (w32 == 32'd0);               // Psot = 0 not supported
                        psot <= w32;
                    end
                    default: ;
                    endcase
                    if (bad) err_code <= 8'd9;
                end
                default: ;
                endcase
            end
            S_SEGE: begin
                state <= S_MFF;
                case (kind)
                K_SIZ: begin
                    have_siz <= 1'b1;
                    bad = (pay != 16'd36 + 16'd3 * {14'd0, cfg_ncomp});
                    if (bad) err_code <= 8'd5;
                end
                K_COD: begin
                    have_cod <= 1'b1;
                    bad = (pay != (scod_prec ? 16'd11 + {13'd0, cfg_nl} : 16'd10));
                    if (bad) err_code <= 8'd6;
                end
                K_QCD: begin
                    have_qcd <= 1'b1;
                    bad = (pay == 16'd0) || (qstyle != 5'd0 && pay[0] == 1'b0);
                    if (bad) err_code <= 8'd7;
                end
                K_POC: begin
                    have_poc <= 1'b1;
                    // whole entries (Csiz < 257, 7 bytes each), at least one
                    bad = (pj != 3'd0) || (npoc_raw == 4'd0);
                    if (bad) err_code <= 8'd13;
                end
                K_SOT: begin
                    in_tph <= 1'b1;
                    bad = (pay != 16'd8);
                    if (bad) err_code <= 8'd9;
                end
                default: ;
                endcase
            end
            S_TILE: if (acc) begin
                tile_data  <= s_data;
                tile_valid <= 1'b1;
                remain     <= remain - 32'd1;
                if (remain == 32'd1)
                    state <= S_MFF;
            end
            default: ;   // S_DONE swallows trailing bytes; S_ERR stops
            endcase

            if (bad) begin
                state <= S_ERR;
                error <= 1'b1;
            end else if (acc && s_last && state != S_DONE &&
                         !(state == S_MCODE && !in_tph && s_data == 8'hD9)) begin
                // the stream may only end on the EOC code byte
                state    <= S_ERR;
                error    <= 1'b1;
                err_code <= 8'd10;
            end
        end
    end
    /* verilator lint_on BLKSEQ */
endmodule

`default_nettype wire
