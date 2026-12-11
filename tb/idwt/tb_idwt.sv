`timescale 1ns/1ps
// idwt97 test: loads a Mallat-layout component from tools/j2kref vectors
// (+IN=x.idwt_in.txt), runs all levels in place and compares every sample with
// +EXP=x.idwt_out.txt. +W +H +NL +REV select geometry/filter; +STALL=n gives n%
// waitrequest and random read latency.
module tb_idwt;
    localparam integer DW = 27;
    localparam integer MAXPIX = 1 << 20;
    reg clk = 0, rst = 1;
    always #5 clk = ~clk;

    reg         start = 0;
    reg [15:0]  W, H;
    reg [2:0]   NL;
    reg         REV;
    wire        busy, done;
    wire [31:0] mem_address;
    wire        mem_read, mem_write;
    wire [DW-1:0] mem_writedata;
    reg         mem_waitrequest = 0;
    reg [DW-1:0] mem_readdata;
    reg         mem_readdatavalid = 0;

    idwt97 #(.DW(DW), .MAXN(4096)) dut (
        .clk(clk), .rst(rst), .start(start), .cfg_width(W), .cfg_height(H), .cfg_nl(NL),
        .cfg_rev(REV), .cfg_base(32'd0), .cfg_stride({16'd0, W}), .busy(busy), .done(done),
        .mem_address(mem_address), .mem_read(mem_read), .mem_write(mem_write),
        .mem_writedata(mem_writedata), .mem_waitrequest(mem_waitrequest),
        .mem_readdata(mem_readdata), .mem_readdatavalid(mem_readdatavalid));

    reg [DW-1:0] mem [0:MAXPIX-1];
    reg [DW-1:0] expv [0:MAXPIX-1];
    integer stall, seed, i, nerr, cyc, w_, h_, nl_, rev_;
    string fin, fexp;

    // in-order read return queue
    reg [31:0] q [0:255];
    integer qh = 0, qt = 0;
    always @(posedge clk) begin
        mem_waitrequest <= (($urandom % 100) < stall);
        mem_readdatavalid <= 0;
        if (mem_read && !mem_waitrequest) begin q[qt % 256] = mem_address; qt = qt + 1; end
        if (mem_write && !mem_waitrequest) mem[mem_address] <= mem_writedata;
        if (qh != qt && (($urandom % 100) >= stall)) begin
            mem_readdata <= mem[q[qh % 256]];
            mem_readdatavalid <= 1;
            qh = qh + 1;
        end
    end

    initial begin
        if (!$value$plusargs("IN=%s", fin) || !$value$plusargs("EXP=%s", fexp)) begin
            $display("need +IN= +EXP="); $finish;
        end
        void'($value$plusargs("W=%d", w_)); void'($value$plusargs("H=%d", h_));
        void'($value$plusargs("NL=%d", nl_)); void'($value$plusargs("REV=%d", rev_));
        if (!$value$plusargs("STALL=%d", stall)) stall = 0;
        if (!$value$plusargs("SEED=%d", seed)) seed = 1;
        void'($urandom(seed));
        W = w_[15:0]; H = h_[15:0]; NL = nl_[2:0]; REV = rev_[0];
        $readmemh(fin, mem, 0, w_ * h_ - 1);
        $readmemh(fexp, expv, 0, w_ * h_ - 1);
        repeat (4) @(posedge clk);
        rst = 0;
        @(posedge clk); start <= 1; @(posedge clk); start <= 0;
        cyc = 0;
        while (!done) begin @(posedge clk); cyc = cyc + 1;
            if (cyc > 50000000) begin $display("FAIL tb_idwt: timeout"); $finish; end
        end
        repeat (2) @(posedge clk);
        nerr = 0;
        for (i = 0; i < w_ * h_; i = i + 1)
            if (mem[i] !== expv[i]) begin
                if (nerr < 10) $display("MISMATCH (%0d,%0d): got %h exp %h", i % w_, i / w_, mem[i], expv[i]);
                nerr = nerr + 1;
            end
        $display("%s tb_idwt %s: %0dx%0d NL=%0d %s, %0d mismatches, stall %0d%%, %0d cycles",
                 (nerr == 0) ? "PASS" : "FAIL", fin, w_, h_, nl_, rev_ ? "5/3" : "9/7", nerr, stall, cyc);
        $finish;
    end
endmodule
