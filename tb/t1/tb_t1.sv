`timescale 1ns/1ps
// t1_core block-level test: replays code-blocks from tools/j2kref vectors
// (+VEC=file.t1.txt) and compares every coefficient bit for bit.
// +STALL=n gives n% random idle cycles on both the byte input and the
// coefficient output; +SEED=s sets the random seed.
module tb_t1;
    localparam integer MAGW = 20;
    reg clk = 0, rst = 1;
    always #5 clk = ~clk;

    reg        cmd_valid = 0;
    wire       cmd_ready;
    reg [5:0]  cmd_w, cmd_h;
    reg [1:0]  cmd_orient;
    reg [4:0]  cmd_numbps;
    reg [7:0]  cmd_npasses;
    reg [15:0] cmd_nbytes;
    reg [7:0]  s_data;
    reg        s_valid = 0;
    wire       s_ready;
    wire       out_valid, out_neg, out_eol, out_last;
    reg        out_ready = 0;
    wire [MAGW-1:0] out_mag;
    wire [4:0] out_x, out_y;
    wire [31:0] out_tag;
    wire       err_t1, busy;

    t1_core #(.MAGW(MAGW)) dut (
        .clk(clk), .rst(rst),
        .cmd_valid(cmd_valid), .cmd_ready(cmd_ready), .cmd_w(cmd_w), .cmd_h(cmd_h),
        .cmd_orient(cmd_orient), .cmd_numbps(cmd_numbps), .cmd_npasses(cmd_npasses),
        .cmd_nbytes(cmd_nbytes), .cmd_tag(32'd0),
        .s_data(s_data), .s_valid(s_valid), .s_ready(s_ready),
        .out_valid(out_valid), .out_ready(out_ready), .out_neg(out_neg), .out_mag(out_mag),
        .out_x(out_x), .out_y(out_y), .out_eol(out_eol), .out_last(out_last), .out_tag(out_tag),
        .err_t1(err_t1), .err_clr(1'b0), .busy(busy));

    integer fd, r, stall, seed, nblk, nerr, ncoef, i, k;
    integer f_comp, f_res, f_bidx, f_or, f_w, f_h, f_nb, f_np, f_nbytes, f_cbx, f_cby, f_sw, f_sh;
    reg [8*8-1:0] tok;
    reg [7:0] bytes [0:65535];
    reg       exp_neg [0:1023];
    reg [31:0] exp_mag [0:1023];
    integer tmpv, tmpn;
    integer cycles_total;
    string vec;

    function automatic bit rnd_stall();
        rnd_stall = (($urandom % 100) < stall);
    endfunction

    // byte feeder
    integer feed_idx, feed_n;
    reg feeding = 0;
    always @(posedge clk) begin
        if (feeding) begin
            if (s_valid && s_ready) feed_idx = feed_idx + 1;
            if (feed_idx < feed_n && !rnd_stall()) begin
                s_valid <= 1; s_data <= bytes[feed_idx];
            end else begin
                s_valid <= 0;
            end
        end else s_valid <= 0;
    end

    always @(posedge clk) out_ready <= !rnd_stall();
    integer last_progress = 0;
    always @(posedge clk) if (!rst) begin
        cycles_total = cycles_total + 1;
        if (out_valid || s_valid) last_progress = cycles_total;
        if (cycles_total - last_progress > 2000000) begin
            $display("FAIL tb_t1: no progress for 2M cycles (block %0d, t1 state %0d, mq state %0d)",
                     nblk, dut.state, dut.u_mq.state);
            $finish;
        end
    end

    initial begin
        if (!$value$plusargs("VEC=%s", vec)) begin $display("need +VEC="); $finish; end
        if (!$value$plusargs("STALL=%d", stall)) stall = 0;
        if (!$value$plusargs("SEED=%d", seed)) seed = 1;
        void'($urandom(seed));
        fd = $fopen(vec, "r");
        if (fd == 0) begin $display("cannot open %s", vec); $fatal(1); end
        nblk = 0; nerr = 0; ncoef = 0; cycles_total = 0;
        repeat (5) @(posedge clk);
        rst = 0;
        forever begin
            r = $fscanf(fd, "%s", tok);
            if (r != 1 || tok == "Z") break;
            r = $fscanf(fd, "%h %h %h %h %h %h %h %h %h %h %h %h %h", f_comp, f_res, f_bidx, f_or,
                        f_w, f_h, f_nb, f_np, f_nbytes, f_cbx, f_cby, f_sw, f_sh);
            for (i = 0; i < f_nbytes; i = i + 1) begin
                if (i % 16 == 0) r = $fscanf(fd, "%s", tok);   // D
                r = $fscanf(fd, "%h", tmpv); bytes[i] = tmpv[7:0];
            end
            r = $fscanf(fd, "%s", tok);  // E
            for (i = 0; i < f_w * f_h; i = i + 1) begin
                r = $fscanf(fd, "%s %h %h", tok, tmpn, tmpv);
                exp_neg[i] = tmpn[0]; exp_mag[i] = tmpv;
            end
            // issue command
            @(posedge clk);
            cmd_w <= f_w[5:0]; cmd_h <= f_h[5:0]; cmd_orient <= f_or[1:0];
            cmd_numbps <= f_nb[4:0]; cmd_npasses <= f_np[7:0]; cmd_nbytes <= f_nbytes[15:0];
            cmd_valid <= 1;
            feed_idx = 0; feed_n = f_nbytes; feeding = 1;
            wait (!cmd_ready);          // accepted: the core left IDLE
            cmd_valid <= 0;
            k = 0;
            while (k < f_w * f_h) begin
                @(posedge clk);
                if (out_valid && out_ready) begin
                    if (out_x != k % f_w || out_y != k / f_w ||
                        out_neg != exp_neg[k] || out_mag != exp_mag[k][MAGW-1:0] ||
                        out_last != (k == f_w * f_h - 1) || out_eol != (k % f_w == f_w - 1)) begin
                        if (nerr < 20)
                            $display("MISMATCH blk %0d (c%0d r%0d b%0d cb %0d,%0d) coef %0d: got neg=%0d mag=%0h x=%0d y=%0d exp neg=%0d mag=%0h",
                                     nblk, f_comp, f_res, f_bidx, f_cbx, f_cby, k, out_neg, out_mag, out_x, out_y,
                                     exp_neg[k], exp_mag[k]);
                        nerr = nerr + 1;
                    end
                    k = k + 1;
                end
            end
            feeding = 0;
            if (feed_idx != f_nbytes) begin
                $display("MISMATCH blk %0d: consumed %0d of %0d bytes", nblk, feed_idx, f_nbytes);
                nerr = nerr + 1;
            end
            ncoef = ncoef + f_w * f_h;
            nblk = nblk + 1;
        end
        if (err_t1) begin $display("unexpected err_t1"); nerr = nerr + 1; end
        $display("%s tb_t1 %s: %0d blocks, %0d coefficients, %0d mismatches, stall %0d%%, %0d cycles",
                 (nerr == 0) ? "PASS" : "FAIL", vec, nblk, ncoef, nerr, stall, cycles_total);
        $finish;
    end
endmodule
