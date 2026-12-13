`timescale 1ns/1ps
`default_nettype none

// dequant + idwt97 testbench, one component.
//
// The coefficient store is loaded from tools/j2kref vectors (<stem>.cmem.txt,
// <stem>.layout.txt, same COEF_W). dequant writes the Mallat-layout samples
// into a sample buffer at OBASE with row stride W + PAD; they are compared with
// <stem>.c<c>.idwt_in.txt. Then idwt97 transforms the same buffer in place and
// the result is compared with <stem>.c<c>.idwt_out.txt. Both masters see
// random waitrequest and random read latency.
//
// plusargs: +QUANT=<quant.txt> +LAYOUT=<layout.txt> +CMEM=<cmem.txt>
//           +IN=<idwt_in.txt> +EXP=<idwt_out.txt> +COMP=<c>
//           [+STALL=<percent>] [+SEED=<n>] [+PAD=<n>] [+OBASE=<n>]
module tb_dq;
    parameter integer COEF_W = 16;
    localparam integer NCOMP = 3;
    localparam integer AVW = 512;
    localparam integer AW = 32;
    localparam integer DW = 27;
    localparam integer MAXPIX = 1 << 21;

    reg clk = 1'b0;
    reg rst = 1'b1;
    always #5 clk = ~clk;

    // configuration
    reg  [15:0] W, H;
    reg  [2:0]  NL;
    reg         REV;
    reg  [1:0]  COMP;
    reg  [NCOMP*5-1:0]     cfg_prec;
    reg  [19*5-1:0]        cfg_expn;
    reg  [19*11-1:0]       cfg_mant;
    reg  [NCOMP*19*AW-1:0] cfg_base;
    reg  [NCOMP*19*16-1:0] cfg_rwords;
    reg  [AW-1:0]          obase, ostride;

    // dequant
    reg              dq_start = 1'b0;
    wire             dq_busy, dq_done;
    wire [AW-1:0]    rd_address;
    wire             rd_read;
    reg              rd_waitrequest = 1'b0;
    reg  [AVW-1:0]   rd_readdata = '0;
    reg              rd_readdatavalid = 1'b0;
    wire [AW-1:0]    dq_wa;
    wire             dq_ww;
    wire [DW-1:0]    dq_wd;
    reg              s_waitrequest = 1'b0;
    wire             err_sat;

    dequant #(.COEF_W(COEF_W), .AVW(AVW), .AW(AW), .DW(DW), .NCOMP(NCOMP)) dq (
        .clk(clk), .rst(rst), .start(dq_start), .cfg_comp(COMP),
        .cfg_width(W), .cfg_height(H), .cfg_nl(NL), .cfg_rev(REV),
        .cfg_prec(cfg_prec), .cfg_expn(cfg_expn), .cfg_mant(cfg_mant),
        .cfg_base(cfg_base), .cfg_rwords(cfg_rwords),
        .cfg_obase(obase), .cfg_ostride(ostride),
        .busy(dq_busy), .done(dq_done),
        .rd_address(rd_address), .rd_read(rd_read), .rd_waitrequest(rd_waitrequest),
        .rd_readdata(rd_readdata), .rd_readdatavalid(rd_readdatavalid),
        .wr_address(dq_wa), .wr_write(dq_ww), .wr_writedata(dq_wd),
        .wr_waitrequest(s_waitrequest),
        .err_sat(err_sat), .err_clr(1'b0));

    // idwt97 on the same buffer
    reg              iw_start = 1'b0;
    wire             iw_busy, iw_done;
    wire [AW-1:0]    iw_a;
    wire             iw_rd, iw_wr;
    wire [DW-1:0]    iw_wd;
    reg  [DW-1:0]    s_readdata = '0;
    reg              s_readdatavalid = 1'b0;

    idwt97 #(.DW(DW), .AW(AW), .MAXN(4096)) idwt (
        .clk(clk), .rst(rst), .start(iw_start), .cfg_width(W), .cfg_height(H), .cfg_nl(NL),
        .cfg_rev(REV), .cfg_base(obase), .cfg_stride(ostride), .busy(iw_busy), .done(iw_done),
        .mem_address(iw_a), .mem_read(iw_rd), .mem_write(iw_wr), .mem_writedata(iw_wd),
        .mem_waitrequest(s_waitrequest), .mem_readdata(s_readdata),
        .mem_readdatavalid(s_readdatavalid));

    // ---------------------------------------------------------------- memories
    reg [AVW-1:0] cmem [longint];
    reg [DW-1:0]  smem [0:MAXPIX-1];
    bit           swr  [0:MAXPIX-1];
    integer stall, seed;

    // coefficient store: in-order read return, random latency
    reg [AW-1:0] cq [0:255];
    integer cqh = 0, cqt = 0;
    always @(posedge clk) begin
        rd_waitrequest   <= (($urandom % 100) < stall);
        rd_readdatavalid <= 1'b0;
        if (rd_read && !rd_waitrequest) begin cq[cqt % 256] = rd_address; cqt = cqt + 1; end
        if (cqh != cqt && (($urandom % 100) >= stall)) begin
            rd_readdata      <= cmem.exists(longint'(cq[cqh % 256])) ? cmem[longint'(cq[cqh % 256])] : '0;
            rd_readdatavalid <= 1'b1;
            cqh = cqh + 1;
        end
    end

    // sample buffer: dequant writes, idwt97 reads and writes
    reg [AW-1:0] sq [0:255];
    integer sqh = 0, sqt = 0;
    always @(posedge clk) begin
        s_waitrequest   <= (($urandom % 100) < stall);
        s_readdatavalid <= 1'b0;
        if (dq_ww && !s_waitrequest) begin
            if (dq_wa >= MAXPIX) $fatal(1, "dequant write outside buffer %0h", dq_wa);
            smem[dq_wa] <= dq_wd;
            swr[dq_wa] = 1'b1;
        end
        if (iw_wr && !s_waitrequest) smem[iw_a] <= iw_wd;
        if (iw_rd && !s_waitrequest) begin sq[sqt % 256] = iw_a; sqt = sqt + 1; end
        if (sqh != sqt && (($urandom % 100) >= stall)) begin
            s_readdata      <= smem[sq[sqh % 256]];
            s_readdatavalid <= 1'b1;
            sqh = sqh + 1;
        end
    end

    // ---------------------------------------------------------------- run
    string f_q, f_layout, f_cmem, f_in, f_exp;
    integer fd, i, x, y, c, b, e, m, pad, ob, cyc, cyc_dq, nerr, nmiss, nc;
    integer w_, h_, nl_, rev_, mct_, comp_, prec_, sgn_;
    reg [31:0] base_v, rw_v;
    reg [63:0] a_v;
    reg [AVW-1:0] w_v;
    reg [DW-1:0] want [0:MAXPIX-1];

    task automatic compare(input string what, output integer bad);
        integer xx, yy;
        reg [AW-1:0] a;
        bad = 0;
        for (yy = 0; yy < h_; yy = yy + 1)
            for (xx = 0; xx < w_; xx = xx + 1) begin
                a = obase + AW'(yy) * ostride + AW'(xx);
                if (smem[a] !== want[yy * w_ + xx]) begin
                    if (bad < 8) $display("%0s mismatch (%0d,%0d): got %h exp %h", what, xx, yy,
                                          smem[a], want[yy * w_ + xx]);
                    bad = bad + 1;
                end
            end
    endtask

    initial begin
        if (!$value$plusargs("QUANT=%s", f_q) || !$value$plusargs("LAYOUT=%s", f_layout) ||
            !$value$plusargs("CMEM=%s", f_cmem) || !$value$plusargs("IN=%s", f_in) ||
            !$value$plusargs("EXP=%s", f_exp))
            $fatal(1, "need +QUANT +LAYOUT +CMEM +IN +EXP");
        if (!$value$plusargs("COMP=%d", comp_)) comp_ = 0;
        if (!$value$plusargs("STALL=%d", stall)) stall = 0;
        if (!$value$plusargs("SEED=%d", seed)) seed = 1;
        if (!$value$plusargs("PAD=%d", pad)) pad = 0;
        if (!$value$plusargs("OBASE=%d", ob)) ob = 0;
        void'($urandom(seed));

        fd = $fopen(f_q, "r");
        if (fd == 0) $fatal(1, "cannot open %0s", f_q);
        void'($fscanf(fd, "%d %d %d %d %d %d", w_, h_, nc, nl_, rev_, mct_));
        cfg_prec = '0; cfg_expn = '0; cfg_mant = '0;
        for (c = 0; c < nc; c = c + 1) begin
            void'($fscanf(fd, "%d %d", prec_, sgn_));
            cfg_prec[c*5 +: 5] = prec_[4:0];
        end
        while ($fscanf(fd, "%d %d %d", b, e, m) == 3) begin
            cfg_expn[b*5 +: 5]   = e[4:0];
            cfg_mant[b*11 +: 11] = m[10:0];
        end
        $fclose(fd);
        W = w_[15:0]; H = h_[15:0]; NL = nl_[2:0]; REV = rev_[0]; COMP = comp_[1:0];
        obase = AW'(ob); ostride = AW'(w_ + pad);
        if (ob + (w_ + pad) * h_ > MAXPIX) $fatal(1, "image too large for the testbench");

        cfg_base = '0; cfg_rwords = '0;
        fd = $fopen(f_layout, "r");
        if (fd == 0) $fatal(1, "cannot open %0s", f_layout);
        while ($fscanf(fd, "%h %h %h %h", c, b, base_v, rw_v) == 4) begin
            cfg_base[(c*19 + b)*AW +: AW] = base_v;
            cfg_rwords[(c*19 + b)*16 +: 16] = rw_v[15:0];
        end
        $fclose(fd);
        fd = $fopen(f_cmem, "r");
        if (fd == 0) $fatal(1, "cannot open %0s", f_cmem);
        while ($fscanf(fd, "%h %h", a_v, w_v) == 2) cmem[longint'(a_v)] = w_v;
        $fclose(fd);

        for (i = 0; i < MAXPIX; i = i + 1) begin smem[i] = DW'(32'h5a5a5a5); swr[i] = 1'b0; end

        repeat (4) @(posedge clk);
        rst = 1'b0;
        @(posedge clk); dq_start <= 1'b1; @(posedge clk); dq_start <= 1'b0;
        cyc = 0;
        while (!dq_done) begin
            @(posedge clk); cyc = cyc + 1;
            if (cyc > 100000000) begin $display("FAIL tb_dq: dequant timeout"); $finish; end
        end
        cyc_dq = cyc;
        repeat (2) @(posedge clk);

        // every Mallat position written exactly inside the window, nothing outside
        nmiss = 0;
        for (y = 0; y < h_; y = y + 1)
            for (x = 0; x < w_; x = x + 1)
                if (!swr[ob + y * (w_ + pad) + x]) nmiss = nmiss + 1;
        for (i = 0; i < MAXPIX; i = i + 1)
            if (swr[i] && (i < ob || i >= ob + (w_ + pad) * h_ || (i - ob) % (w_ + pad) >= w_))
                nmiss = nmiss + 1;
        $readmemh(f_in, want, 0, w_ * h_ - 1);
        compare("dequant", nerr);
        nerr = nerr + nmiss;
        if (nmiss != 0) $display("dequant: %0d positions not written or written outside", nmiss);
        if (err_sat) begin $display("dequant: err_sat set"); nerr = nerr + 1; end

        @(posedge clk); iw_start <= 1'b1; @(posedge clk); iw_start <= 1'b0;
        cyc = 0;
        while (!iw_done) begin
            @(posedge clk); cyc = cyc + 1;
            if (cyc > 100000000) begin $display("FAIL tb_dq: idwt timeout"); $finish; end
        end
        repeat (2) @(posedge clk);
        $readmemh(f_exp, want, 0, w_ * h_ - 1);
        compare("idwt", i);
        nerr = nerr + i;

        $display("%s tb_dq %0s c%0d: %0dx%0d NL=%0d %0s COEF_W=%0d stride=%0d base=%0d, %0d mismatches, stall %0d%%, dequant %0d cycles, idwt %0d cycles",
                 (nerr == 0) ? "PASS" : "FAIL", f_cmem, comp_, w_, h_, nl_, rev_ ? "5/3" : "9/7",
                 COEF_W, w_ + pad, ob, nerr, stall, cyc_dq, cyc);
        $finish;
    end
endmodule

`default_nettype wire
