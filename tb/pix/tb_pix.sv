`timescale 1ns/1ps
`default_nettype none

// pixel_out testbench: streams the IDWT output of every component
// (<stem>.c<c>.idwt_out.txt) through pixel_out with random gaps on the input
// and random backpressure on the output, and compares each output pixel with
// <stem>.c<c>.pix.txt written by tools/j2kref.
//
// plusargs: +QUANT=<quant.txt> +VEC=<dir>/<stem> [+STALL=<percent>] [+SEED=<n>]
module tb_pix;
    localparam integer DW = 27;
    localparam integer MAXPIX = 1 << 20;

    reg clk = 1'b0;
    reg rst = 1'b1;
    always #5 clk = ~clk;

    reg  [1:0]   ncomp;
    reg          rev, mct;
    reg  [14:0]  prec;
    reg  [2:0]   sgn;
    reg          in_valid = 1'b0;
    wire         in_ready;
    reg  [3*DW-1:0] in_s = '0;
    wire         out_valid;
    reg          out_ready = 1'b0;
    wire [47:0]  out_pix;

    pixel_out #(.DW(DW)) dut (
        .clk(clk), .rst(rst), .cfg_ncomp(ncomp), .cfg_rev(rev), .cfg_mct(mct),
        .cfg_prec(prec), .cfg_signed(sgn),
        .in_valid(in_valid), .in_ready(in_ready), .in_s(in_s),
        .out_valid(out_valid), .out_ready(out_ready), .out_pix(out_pix));

    reg [DW-1:0] smp0 [0:MAXPIX-1];
    reg [DW-1:0] smp1 [0:MAXPIX-1];
    reg [DW-1:0] smp2 [0:MAXPIX-1];
    reg [47:0]   pix  [0:MAXPIX-1];
    reg [15:0]   tmp  [0:MAXPIX-1];
    string f_q, stem;
    reg [47:0] cmask;
    integer fd, c, w_, h_, nc, nl_, rev_, mct_, p_, s_, stall, seed, n, nin, nout, nerr, cyc;

    // input side
    always @(posedge clk) begin
        if (!rst) begin
            if (in_valid && in_ready) nin = nin + 1;
            if (!in_valid || in_ready) begin
                if (nin < n && (($urandom % 100) >= stall)) begin
                    in_valid <= 1'b1;
                    in_s <= {smp2[nin], smp1[nin], smp0[nin]};
                end else begin
                    in_valid <= 1'b0;
                end
            end
            out_ready <= (($urandom % 100) >= stall);
            if (out_valid && out_ready) begin
                if ((out_pix & cmask) !== pix[nout]) begin
                    if (nerr < 8) $display("mismatch pixel %0d: got %h exp %h", nout,
                                           out_pix & cmask, pix[nout]);
                    nerr = nerr + 1;
                end
                nout = nout + 1;
            end
        end
    end

    initial begin
        if (!$value$plusargs("QUANT=%s", f_q) || !$value$plusargs("VEC=%s", stem))
            $fatal(1, "need +QUANT +VEC");
        if (!$value$plusargs("STALL=%d", stall)) stall = 0;
        if (!$value$plusargs("SEED=%d", seed)) seed = 1;
        void'($urandom(seed));
        fd = $fopen(f_q, "r");
        if (fd == 0) $fatal(1, "cannot open %0s", f_q);
        void'($fscanf(fd, "%d %d %d %d %d %d", w_, h_, nc, nl_, rev_, mct_));
        prec = '0; sgn = '0;
        for (c = 0; c < nc; c = c + 1) begin
            void'($fscanf(fd, "%d %d", p_, s_));
            prec[c*5 +: 5] = p_[4:0];
            sgn[c] = s_[0];
        end
        $fclose(fd);
        ncomp = nc[1:0]; rev = rev_[0]; mct = mct_[0];
        n = w_ * h_;
        if (n > MAXPIX) $fatal(1, "image too large for the testbench");
        cmask = (nc == 1) ? 48'h0000_0000_ffff : 48'hffff_ffff_ffff;
        for (int i = 0; i < n; i++) begin smp1[i] = '0; smp2[i] = '0; pix[i] = '0; end
        $readmemh($sformatf("%0s.c0.idwt_out.txt", stem), smp0, 0, n - 1);
        if (nc == 3) begin
            $readmemh($sformatf("%0s.c1.idwt_out.txt", stem), smp1, 0, n - 1);
            $readmemh($sformatf("%0s.c2.idwt_out.txt", stem), smp2, 0, n - 1);
        end
        for (c = 0; c < nc; c = c + 1) begin
            $readmemh($sformatf("%0s.c%0d.pix.txt", stem, c), tmp, 0, n - 1);
            for (int i = 0; i < n; i++) pix[i][c*16 +: 16] = tmp[i];
        end
        nin = 0; nout = 0; nerr = 0;
        repeat (4) @(posedge clk);
        rst = 1'b0;
        cyc = 0;
        while (nout < n) begin
            @(posedge clk); cyc = cyc + 1;
            if (cyc > 50000000) begin $display("FAIL tb_pix: timeout (%0d of %0d)", nout, n); $finish; end
        end
        repeat (4) @(posedge clk);
        if (out_valid) begin $display("extra output"); nerr = nerr + 1; end
        $display("%s tb_pix %0s: %0dx%0d ncomp=%0d %0s mct=%0d, %0d pixels, %0d mismatches, stall %0d%%, %0d cycles",
                 (nerr == 0) ? "PASS" : "FAIL", stem, w_, h_, nc, rev_ ? "5/3" : "9/7", mct_, n, nerr,
                 stall, cyc);
        $finish;
    end
endmodule

`default_nettype wire
