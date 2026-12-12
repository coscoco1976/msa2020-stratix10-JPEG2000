`timescale 1ns/1ps
`default_nettype none

// Front-end testbench: whole .j2k file -> j2k_frontend -> memory model,
// compared word by word with the coefficient store written by tools/j2kref
// (<stem>.cmem.txt, same COEF_W). Random stalls on the codestream input and
// random waitrequest on the write master.
//
// plusargs: +J2K=<file> +LAYOUT=<layout.txt> +CMEM=<cmem.txt> +NBLK=<n>
//           [+STALL=<percent>] [+SEED=<n>] [+EXPECT_ERR=1] [+MAXCYC=<n>]
// The PASS line reports the frame's cycle count and a PERF line gives the
// Tier-2 finish cycle and the busy share of each Tier-1 core.
module tb_fe;
    parameter integer COEF_W = 16;
    parameter integer NT1 = 16;
    localparam integer NCOMP = 3;
    localparam integer AVW = 512;
    localparam integer AW = 32;

    reg clk = 1'b0;
    reg rst = 1'b1;
    always #5 clk = ~clk;

    reg  [7:0] s_data;
    reg        s_valid;
    wire       s_ready;
    reg        s_last;

    reg  [NCOMP*19*AW-1:0] cfg_base;
    reg  [NCOMP*19*16-1:0] cfg_rwords;

    wire [AW-1:0]    avm_address;
    wire             avm_write;
    wire [AVW-1:0]   avm_writedata;
    wire [AVW/8-1:0] avm_byteenable;
    wire [3:0]       avm_burstcount;
    reg              avm_waitrequest;

    wire blk_done, t2_done, t1_busy;
    wire err_parse, err_t2, err_range, err_t1, err_ovf;
    wire [7:0] err_parse_code, err_t2_code;
    wire cfg_valid, cfg_rev;
    wire [15:0] cfg_width, cfg_height;
    wire [1:0] cfg_ncomp;
    wire [NCOMP*5-1:0] cfg_prec;
    wire [NCOMP-1:0] cfg_signed;
    wire [2:0] cfg_nl, cfg_guard;
    wire [19*5-1:0] cfg_expn;
    wire [19*11-1:0] cfg_mant;

    j2k_frontend #(.NCOMP(NCOMP), .COEF_W(COEF_W), .AVW(AVW), .AW(AW), .NT1(NT1)) dut (
        .clk(clk), .rst(rst),
        .s_data(s_data), .s_valid(s_valid), .s_ready(s_ready), .s_last(s_last),
        .cfg_base(cfg_base), .cfg_rwords(cfg_rwords),
        .cfg_valid(cfg_valid), .cfg_width(cfg_width), .cfg_height(cfg_height),
        .cfg_ncomp(cfg_ncomp), .cfg_prec(cfg_prec), .cfg_signed(cfg_signed),
        .cfg_nl(cfg_nl), .cfg_rev(cfg_rev), .cfg_guard(cfg_guard),
        .cfg_expn(cfg_expn), .cfg_mant(cfg_mant),
        .avm_address(avm_address), .avm_write(avm_write), .avm_writedata(avm_writedata),
        .avm_byteenable(avm_byteenable), .avm_burstcount(avm_burstcount),
        .avm_waitrequest(avm_waitrequest),
        .blk_done(blk_done), .t2_done(t2_done), .t1_busy(t1_busy),
        .err_parse(err_parse), .err_parse_code(err_parse_code),
        .err_t2(err_t2), .err_t2_code(err_t2_code), .err_range(err_range),
        .err_t1(err_t1), .err_ovf(err_ovf), .err_clr(1'b0)
    );

    // ------------------------------------------------------------ stimulus
    reg [7:0] cs [0:(1<<22)-1];
    integer   cs_len;
    integer   stall, seed, nblk, expect_err, dbg, any_end;
    longint   maxcyc;
    string    f_j2k, f_layout, f_cmem;

    // memory model
    reg [AVW-1:0] mem [longint];
    integer nwrites;
    integer blocks;
    integer cycles;
    integer idle;
    integer k;

    always @(posedge clk) begin
        if (rst) begin
            avm_waitrequest <= 1'b0;
        end else begin
            avm_waitrequest <= ($urandom % 100) < stall;
            if (avm_write && !avm_waitrequest) begin
                if (!mem.exists(longint'(avm_address))) mem[longint'(avm_address)] = '0;
                for (k = 0; k < AVW/8; k = k + 1)
                    if (avm_byteenable[k])
                        mem[longint'(avm_address)][k*8 +: 8] = avm_writedata[k*8 +: 8];
                nwrites = nwrites + 1;
            end
            if (blk_done) blocks = blocks + 1;
        end
    end

    integer pos;
    always @(posedge clk) begin
        if (rst) begin
            pos     <= 0;
            s_valid <= 1'b0;
            s_data  <= 8'd0;
            s_last  <= 1'b0;
        end else begin
            if (s_valid && s_ready) begin
                s_valid <= 1'b0;
            end
            if ((!s_valid || s_ready) && pos < cs_len) begin
                if (($urandom % 100) >= stall) begin
                    s_valid <= 1'b1;
                    s_data  <= cs[pos];
                    s_last  <= (pos == cs_len - 1);
                    pos     <= pos + 1;
                end
            end
        end
    end

    // throughput statistics
    longint core_cyc [0:NT1-1];
    longint t2_done_at;
    integer ci2;
    initial begin
        for (ci2 = 0; ci2 < NT1; ci2 = ci2 + 1) core_cyc[ci2] = 0;
        t2_done_at = -1;
    end
    always @(posedge clk) if (!rst) begin
        for (int i = 0; i < NT1; i++) if (dut.t1_core_busy[i]) core_cyc[i] = core_cyc[i] + 1;
        if (t2_done && t2_done_at < 0) t2_done_at = cycles;
    end
    task automatic report_perf();
        longint mn, mx, sum;
        mn = core_cyc[0]; mx = core_cyc[0]; sum = 0;
        for (int i = 0; i < NT1; i++) begin
            if (core_cyc[i] < mn) mn = core_cyc[i];
            if (core_cyc[i] > mx) mx = core_cyc[i];
            sum = sum + core_cyc[i];
        end
        $display("PERF nt1=%0d cycles=%0d t2_done=%0d core_busy_min=%0d avg=%0d max=%0d (%0d%% of frame)",
                 NT1, cycles, t2_done_at, mn, sum / NT1, mx, (sum * 100) / (NT1 * longint'(cycles)));
    endtask

    task automatic check_results();
        if (any_end != 0) begin
            // robustness run: any clean end (done or an error flag) passes
            $display("PASS terminated: parse=%0d/%0d t2=%0d/%0d t1=%0d range=%0d ovf=%0d blocks=%0d cycles=%0d",
                     err_parse, err_parse_code, err_t2, err_t2_code, err_t1, err_range, err_ovf,
                     blocks, cycles);
            return;
        end
            if (expect_err != 0) begin
                if (err_parse || err_t2 || err_t1 || err_range)
                    $display("PASS (expected error) parse=%0d/%0d t2=%0d/%0d t1=%0d range=%0d cycles=%0d",
                             err_parse, err_parse_code, err_t2, err_t2_code, err_t1, err_range, cycles);
                else
                    $display("FAIL expected an error flag, none set");
                return;
            end
            if (err_parse || err_t2) begin
                $display("FAIL error: parse=%0d code=%0d t2=%0d code=%0d", err_parse, err_parse_code,
                         err_t2, err_t2_code);
                return;
            end

            nexp = 0; nbad = 0;
            if ($value$plusargs("CMEM=%s", f_cmem)) begin
                fd = $fopen(f_cmem, "r");
                if (fd == 0) $fatal(1, "cannot open %0s", f_cmem);
                while ($fscanf(fd, "%h %h", a_v, w_v) == 2) begin
                    nexp = nexp + 1;
                    if (!mem.exists(longint'(a_v))) begin
                        if (w_v != '0) begin
                            if (nbad < 5) $display("missing word at %0h", a_v);
                            nbad = nbad + 1;
                        end
                    end else if (mem[longint'(a_v)] != w_v) begin
                        if (nbad < 5) $display("mismatch at %0h\n got %0h\n exp %0h", a_v,
                                               mem[longint'(a_v)], w_v);
                        nbad = nbad + 1;
                    end
                end
                $fclose(fd);
                if (mem.num() != nexp) begin
                    $display("written %0d distinct words, expected %0d", mem.num(), nexp);
                    nbad = nbad + 1;
                end
            end
            if (nblk >= 0 && blocks != nblk) begin
                $display("blocks stored %0d, expected %0d", blocks, nblk);
                nbad = nbad + 1;
            end
            if (err_t1 || err_range) $display("note: err_t1=%0d err_range=%0d", err_t1, err_range);
            report_perf();
            if (nbad == 0)
                $display("PASS %0s: %0dx%0d ncomp=%0d nl=%0d %0s, %0d blocks, %0d words, ovf=%0d, %0d cycles",
                         f_j2k, cfg_width, cfg_height, cfg_ncomp, cfg_nl, cfg_rev ? "5/3" : "9/7",
                         blocks, nexp, err_ovf, cycles);
            else
                $display("FAIL %0s: %0d problems", f_j2k, nbad);
    endtask

    integer fd, rc, c, b;
    reg [31:0] base_v, rw_v;
    reg [63:0] a_v;
    reg [AVW-1:0] w_v;
    integer nexp, nbad;

    initial begin
        stall = 0; seed = 1; nblk = -1; expect_err = 0; dbg = 0;
        void'($value$plusargs("DBG=%d", dbg));
        any_end = 0;
        void'($value$plusargs("ANY_END=%d", any_end));
        maxcyc = 50000000;
        void'($value$plusargs("MAXCYC=%d", maxcyc));
        nwrites = 0; blocks = 0;
        void'($value$plusargs("STALL=%d", stall));
        void'($value$plusargs("SEED=%d", seed));
        void'($value$plusargs("NBLK=%d", nblk));
        void'($value$plusargs("EXPECT_ERR=%d", expect_err));
        if (!$value$plusargs("J2K=%s", f_j2k)) $fatal(1, "need +J2K");
        void'($urandom(seed));

        fd = $fopen(f_j2k, "rb");
        if (fd == 0) $fatal(1, "cannot open %0s", f_j2k);
        cs_len = 0;
        while (1) begin
            c = $fgetc(fd);
            if (c < 0) break;
            cs[cs_len] = c[7:0];
            cs_len = cs_len + 1;
        end
        $fclose(fd);

        cfg_base = '0;
        cfg_rwords = '0;
        if ($value$plusargs("LAYOUT=%s", f_layout)) begin
            fd = $fopen(f_layout, "r");
            if (fd == 0) $fatal(1, "cannot open %0s", f_layout);
            while ($fscanf(fd, "%h %h %h %h", c, b, base_v, rw_v) == 4) begin
                cfg_base[(c*19+b)*AW +: AW] = base_v;
                cfg_rwords[(c*19+b)*16 +: 16] = rw_v[15:0];
            end
            $fclose(fd);
        end

        repeat (5) @(posedge clk);
        rst = 1'b0;

        cycles = 0;
        idle = 0;
        while (1) begin
            @(posedge clk);
            cycles = cycles + 1;
            if (dbg != 0 && (cycles % dbg) == 0)
                $display("[%0d] parse=%0d t2=%0d t1busy=%0d blocks=%0d in=%0d/%0d",
                         cycles, dut.u_parse.state, dut.u_t2.state, t1_busy, blocks, pos, cs_len);
            if (err_parse || err_t2) break;
            if (t2_done && !t1_busy && (nblk < 0 || blocks >= nblk)) begin
                idle = idle + 1;
                if (idle > 200) begin
                    cycles = cycles - idle;   // frame time: until the front end went idle
                    break;
                end
            end else begin
                idle = 0;
            end
            if (cycles > maxcyc) begin
                $display("FAIL timeout: blocks=%0d", blocks);
                $finish;
            end
        end

        check_results();
        $finish;
    end
endmodule

`default_nettype wire
