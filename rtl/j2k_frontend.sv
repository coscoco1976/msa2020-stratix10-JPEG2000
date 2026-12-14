`default_nettype none

// Decoder front end: codestream -> coefficient store.
//
//   codestream_parser -> tier2_packet_parser -> t1_core -> coef_writer -> Avalon-MM
//
// One t1_core instance (functional v0). The review's 16-core cluster with a
// dispatcher and reorder buffer replaces the single t1_core in a later stage;
// tier2_packet_parser's command/byte interface and coef_writer's input stream
// stay the same.
//
// dci_checker watches the same input bytes and reports DCI codestream rule
// violations on dci_viol / dci_warn (see rtl/dci_checker.sv for the bits);
// lim_frame / lim_comp are the byte limits for the frame rate in use. It does
// not stop decoding. After a parse or Tier-2 error the front end keeps taking
// (and dropping) input bytes up to s_last, so the checker sees the whole
// frame and the source is not left stalled.
//
// cfg_base / cfg_rwords (coefficient store layout) are written by the host,
// same as tools/j2kref coef_layout. The coding parameters decoded from the
// codestream are exported on cfg_* for the IDWT stage and the host.
module j2k_frontend #(
    parameter integer NCOMP    = 3,
    parameter integer COEF_W   = 16,
    parameter integer AVW      = 512,
    parameter integer AW       = 32,
    parameter integer MAGW     = 20,
    parameter integer MAXCB    = 64,
    parameter integer MAX_DESC = 8192
) (
    input  wire                     clk,
    input  wire                     rst,

    // codestream input
    input  wire [7:0]               s_data,
    input  wire                     s_valid,
    output wire                     s_ready,
    input  wire                     s_last,

    // coefficient store layout (host)
    input  wire [NCOMP*19*AW-1:0]   cfg_base,
    input  wire [NCOMP*19*16-1:0]   cfg_rwords,

    // DCI conformance (host limits, results)
    input  wire [31:0]              lim_frame,      // 24 fps: 1302083, 2K 48 fps: 651041
    input  wire [31:0]              lim_comp,       // 24 fps: 1041666, 2K 48 fps: 520833
    output wire [25:0]              dci_viol,
    output wire [2:0]               dci_warn,
    output wire                     dci_done,
    output wire                     dci_err,

    // decoded coding parameters
    output wire                     cfg_valid,
    output wire [15:0]              cfg_width,
    output wire [15:0]              cfg_height,
    output wire [1:0]               cfg_ncomp,
    output wire [NCOMP*5-1:0]       cfg_prec,
    output wire [NCOMP-1:0]         cfg_signed,
    output wire [2:0]               cfg_nl,
    output wire                     cfg_rev,
    output wire                     cfg_mct,
    output wire [2:0]               cfg_guard,
    output wire [19*5-1:0]          cfg_expn,
    output wire [19*11-1:0]         cfg_mant,

    // coefficient store write master
    output wire [AW-1:0]            avm_address,
    output wire                     avm_write,
    output wire [AVW-1:0]           avm_writedata,
    output wire [AVW/8-1:0]         avm_byteenable,
    output wire [3:0]               avm_burstcount,
    input  wire                     avm_waitrequest,

    output wire                     blk_done,       // pulse per code-block stored
    output wire                     t2_done,        // all packets dispatched
    output wire                     t1_busy,

    // errors (review v1.0 4.2)
    output wire                     err_parse,
    output wire [7:0]               err_parse_code,
    output wire                     err_t2,
    output wire [7:0]               err_t2_code,
    output wire                     err_range,
    output wire                     warn_nsop,      // SOP Nsop out of sequence (decoded anyway)
    output wire                     err_t1,
    output wire                     err_ovf,
    input  wire                     err_clr
);
    localparam integer TAGW = 21;   // {comp[1:0], bidx[4:0], cbx[6:0], cby[6:0]}

    wire [2:0] cfg_prog;
    wire [7*8-1:0] cfg_pp;
    wire [3:0] cfg_npoc;
    wire [8*13-1:0] cfg_poc;
    wire       cfg_sop, cfg_eph;

    wire [7:0] t_data;
    wire       t_valid, t_ready, t_eoc;
    wire       ps_done;
    wire       ps_ready;
    wire       pkt_start;
    wire [1:0] pkt_comp;
    wire [2:0] pkt_res;
    wire       dci_is4k;

    // drain the input after a parse / Tier-2 error (the checker needs the rest)
    assign s_ready = ps_ready || err_parse || err_t2;

    dci_checker u_dci (
        .clk(clk), .rst(rst),
        .s_data(s_data), .s_acc(s_valid && s_ready), .s_last(s_last),
        .lim_frame(lim_frame), .lim_comp(lim_comp),
        .pkt_start(pkt_start), .pkt_comp(pkt_comp), .pkt_res(pkt_res),
        .t_take(t_valid && t_ready),
        .t2_err(err_t2),
        .dci_viol(dci_viol), .dci_warn(dci_warn), .dci_done(dci_done), .dci_is4k(dci_is4k)
    );
    assign dci_err = |dci_viol;

    codestream_parser #(.NCOMP(NCOMP)) u_parse (
        .clk(clk), .rst(rst),
        .s_data(s_data), .s_valid(s_valid), .s_ready(ps_ready), .s_last(s_last),
        .cfg_valid(cfg_valid), .cfg_width(cfg_width), .cfg_height(cfg_height),
        .cfg_ncomp(cfg_ncomp), .cfg_prec(cfg_prec), .cfg_signed(cfg_signed),
        .cfg_nl(cfg_nl), .cfg_prog(cfg_prog), .cfg_guard(cfg_guard), .cfg_rev(cfg_rev),
        .cfg_expn(cfg_expn), .cfg_mant(cfg_mant), .cfg_mct(cfg_mct),
        .cfg_pp(cfg_pp), .cfg_npoc(cfg_npoc), .cfg_poc(cfg_poc),
        .cfg_sop(cfg_sop), .cfg_eph(cfg_eph),
        .tile_data(t_data), .tile_valid(t_valid), .tile_ready(t_ready), .tile_eoc(t_eoc),
        .done(ps_done), .error(err_parse), .err_code(err_parse_code)
    );

    wire        c_valid, c_ready;
    wire [5:0]  c_w, c_h;
    wire [1:0]  c_orient, c_comp;
    wire [4:0]  c_numbps, c_bidx;
    wire [7:0]  c_npasses;
    wire [15:0] c_nbytes;
    wire [2:0]  c_res;
    wire [6:0]  c_cbx, c_cby;
    wire [7:0]  b_data;
    wire        b_valid, b_ready;

    tier2_packet_parser #(.MAXCB(MAXCB), .MAX_DESC(MAX_DESC)) u_t2 (
        .clk(clk), .rst(rst),
        .cfg_valid(cfg_valid), .cfg_width(cfg_width), .cfg_height(cfg_height),
        .cfg_ncomp(cfg_ncomp), .cfg_nl(cfg_nl),
        .cfg_guard(cfg_guard), .cfg_expn(cfg_expn),
        .cfg_pp(cfg_pp), .cfg_npoc(cfg_npoc), .cfg_poc(cfg_poc),
        .cfg_sop(cfg_sop), .cfg_eph(cfg_eph),
        .t_data(t_data), .t_valid(t_valid), .t_ready(t_ready), .t_eoc(t_eoc),
        .cmd_valid(c_valid), .cmd_ready(c_ready), .cmd_w(c_w), .cmd_h(c_h),
        .cmd_orient(c_orient), .cmd_numbps(c_numbps), .cmd_npasses(c_npasses),
        .cmd_nbytes(c_nbytes), .cmd_comp(c_comp), .cmd_res(c_res), .cmd_bidx(c_bidx),
        .cmd_cbx(c_cbx), .cmd_cby(c_cby),
        .o_data(b_data), .o_valid(b_valid), .o_ready(b_ready),
        .done(t2_done), .error(err_t2), .err_code(err_t2_code), .err_range(err_range),
        .warn_nsop(warn_nsop),
        .pkt_start(pkt_start), .pkt_comp(pkt_comp), .pkt_res(pkt_res)
    );

    wire            q_valid, q_ready, q_neg, q_eol, q_last;
    wire [MAGW-1:0] q_mag;
    wire [4:0]      q_x, q_y;
    wire [TAGW-1:0] q_tag;

    t1_core #(.MAGW(MAGW), .TAGW(TAGW)) u_t1 (
        .clk(clk), .rst(rst),
        .cmd_valid(c_valid), .cmd_ready(c_ready), .cmd_w(c_w), .cmd_h(c_h),
        .cmd_orient(c_orient), .cmd_numbps(c_numbps), .cmd_npasses(c_npasses),
        .cmd_nbytes(c_nbytes), .cmd_tag({c_comp, c_bidx, c_cbx, c_cby}),
        .s_data(b_data), .s_valid(b_valid), .s_ready(b_ready),
        .out_valid(q_valid), .out_ready(q_ready), .out_neg(q_neg), .out_mag(q_mag),
        .out_x(q_x), .out_y(q_y), .out_eol(q_eol), .out_last(q_last), .out_tag(q_tag),
        .err_t1(err_t1), .err_clr(err_clr), .busy(t1_busy)
    );

    coef_writer #(.COEF_W(COEF_W), .MAGW(MAGW), .AVW(AVW), .AW(AW),
                  .NCOMP(NCOMP), .NBAND(19)) u_cw (
        .clk(clk), .rst(rst),
        .cfg_base(cfg_base), .cfg_rwords(cfg_rwords),
        .in_valid(q_valid), .in_ready(q_ready), .in_neg(q_neg), .in_mag(q_mag),
        .in_x(q_x), .in_y(q_y), .in_eol(q_eol), .in_last(q_last),
        .in_comp(q_tag[20:19]), .in_bidx(q_tag[18:14]),
        .in_cbx(q_tag[13:7]), .in_cby(q_tag[6:0]),
        .avm_address(avm_address), .avm_write(avm_write), .avm_writedata(avm_writedata),
        .avm_byteenable(avm_byteenable), .avm_burstcount(avm_burstcount),
        .avm_waitrequest(avm_waitrequest),
        .blk_done(blk_done), .err_ovf(err_ovf), .err_clr(err_clr)
    );

    wire unused_ok = ps_done | (|c_res) | (|cfg_prog) | dci_is4k;
endmodule

`default_nettype wire
