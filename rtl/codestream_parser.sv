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
//   COD   1 quality layer, no MCT, NL <= 6, 32x32 code-blocks, code-block
//         style 0, default precincts (none, or every PPx/PPy = 15),
//         no SOP/EPH, progression 0..4
//   QCD   no quantization (0), scalar derived (1) or scalar expounded (2)
//   SOT   tile 0 only, Psot != 0; several tile-parts are concatenated
//   skipped: COM, TLM, PLM, CRG, CAP, CPF (main header); COM, PLT (tile-part)
//   rejected: COC, QCC, RGN, POC, PPM, PPT, tile-part COD/QCD, unknown markers
//
// Subband exponents/mantissas are given per subband index b (0 = LL, then
// 3*(r-1)+orient for resolution r = 1..NL, orient 1 HL, 2 LH, 3 HH). For the
// derived style they are expanded here (expn_b = e0 - nl + nb).
//
// err_code: 1 no SOC, 2 marker expected, 3 bad segment length, 4 unsupported
// main-header marker, 5 SIZ outside profile, 6 COD outside profile, 7 bad QCD,
// 8 SOT before SIZ/COD/QCD, 9 bad SOT/Psot, 10 stream ended before EOC,
// 11 unsupported tile-part header marker, 12 EOC before any tile data.
module codestream_parser #(
    parameter integer NCOMP  = 3,
    parameter integer MAXDIM = 8192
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

    // segment kinds
    localparam [2:0] K_SKIP = 3'd0;
    localparam [2:0] K_SIZ  = 3'd1;
    localparam [2:0] K_COD  = 3'd2;
    localparam [2:0] K_QCD  = 3'd3;
    localparam [2:0] K_SOT  = 3'd4;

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
    endgenerate

    wire        acc = s_valid && s_ready;
    wire [31:0] w32 = {sh, s_data};
    wire [15:0] seglen = {len_hi, s_data};
    wire [6:0]  nbands = {4'd0, cfg_nl} * 7'd3 + 7'd1;
    wire [4:0]  rm1 = {2'd0, cr} - 5'd1;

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
                        end else if (psot == tp_cnt + 32'd1) begin
                            state <= S_MFF;      // empty tile-part
                        end else begin
                            remain    <= psot - tp_cnt - 32'd1;
                            seen_tile <= 1'b1;
                            state     <= S_TILE;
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
                    // COM, TLM, PLM, CRG, CAP, CPF: skipped in the main header only
                    8'h64, 8'h55, 8'h57, 8'h63, 8'h50, 8'h59: bad = cfg_valid;
                    8'h90: begin
                        kind   <= K_SOT;
                        cnt_on <= 1'b1;
                        tp_cnt <= 32'd2;
                        if (!cfg_valid) begin
                            if (!(have_siz && have_cod && have_qcd)) begin
                                bad = 1'b1;
                                err_code <= 8'd8;
                            end else begin
                                state <= S_CFG;
                                cb    <= 5'd0;
                                cr    <= 3'd0;
                            end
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
            S_CFG: begin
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
                    state     <= S_LENH;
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
                        bad = (s_data[7:1] != 7'd0);        // SOP/EPH/other
                    end
                    16'd1: begin
                        bad = (s_data > 8'd4);
                        cfg_prog <= s_data[2:0];
                    end
                    16'd2: ;                                // layers, high byte
                    16'd3: bad = (w32[15:0] != 16'd1);      // quality layers
                    16'd4: bad = (s_data != 8'd0);          // MCT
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
                    default: bad = (s_data != 8'hFF);       // precinct 2^15 x 2^15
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
