`timescale 1ns/1ps
`default_nettype none

// Front-end testbench: whole .j2k file -> j2k_frontend -> memory model,
// compared word by word with the coefficient store written by tools/j2kref
// (<stem>.cmem.txt, same COEF_W). Random stalls on the codestream input and
// random waitrequest on the write master.
//
// plusargs: +J2K=<file> +LAYOUT=<layout.txt> +CMEM=<cmem.txt> +NBLK=<n>
//           [+QUANT=<quant.txt>] [+STALL=<percent>] [+SEED=<n>] [+EXPECT_ERR=1]
// +QUANT also checks the published image/quantisation parameters.
// DCI conformance: +DCI=<viol hex> [+DCIW=<warn hex>] compares dci_viol /
// dci_warn with tools/j2kref/dci_check.py --mask; +LIMF / +LIMC set the byte
// limits (default 24 fps: 1302083 / 1041666); +DCI_ONLY=1 checks only the DCI
// flags (decode errors allowed, nothing else compared).
// +NSOPW=<0|1> compares warn_nsop (SOP Nsop out of sequence) with the model.
module tb_fe;
    parameter integer COEF_W = 16;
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
    wire err_parse, err_t2, err_range, err_t1, err_ovf, warn_nsop;
    wire [7:0] err_parse_code, err_t2_code;
    wire cfg_valid, cfg_rev, cfg_mct;
    wire [15:0] cfg_width, cfg_height;
    wire [1:0] cfg_ncomp;
    wire [NCOMP*5-1:0] cfg_prec;
    wire [NCOMP-1:0] cfg_signed;
    wire [2:0] cfg_nl, cfg_guard;
    wire [19*5-1:0] cfg_expn;
    wire [19*11-1:0] cfg_mant;
    reg  [31:0] lim_frame, lim_comp;
    wire [25:0] dci_viol;
    wire [2:0]  dci_warn;
    wire        dci_done, dci_err;

    j2k_frontend #(.NCOMP(NCOMP), .COEF_W(COEF_W), .AVW(AVW), .AW(AW)) dut (
        .clk(clk), .rst(rst),
        .s_data(s_data), .s_valid(s_valid), .s_ready(s_ready), .s_last(s_last),
        .cfg_base(cfg_base), .cfg_rwords(cfg_rwords),
        .lim_frame(lim_frame), .lim_comp(lim_comp),
        .dci_viol(dci_viol), .dci_warn(dci_warn), .dci_done(dci_done), .dci_err(dci_err),
        .cfg_valid(cfg_valid), .cfg_width(cfg_width), .cfg_height(cfg_height),
        .cfg_ncomp(cfg_ncomp), .cfg_prec(cfg_prec), .cfg_signed(cfg_signed),
        .cfg_nl(cfg_nl), .cfg_rev(cfg_rev), .cfg_mct(cfg_mct), .cfg_guard(cfg_guard),
        .cfg_expn(cfg_expn), .cfg_mant(cfg_mant),
        .avm_address(avm_address), .avm_write(avm_write), .avm_writedata(avm_writedata),
        .avm_byteenable(avm_byteenable), .avm_burstcount(avm_burstcount),
        .avm_waitrequest(avm_waitrequest),
        .blk_done(blk_done), .t2_done(t2_done), .t1_busy(t1_busy),
        .err_parse(err_parse), .err_parse_code(err_parse_code),
        .err_t2(err_t2), .err_t2_code(err_t2_code), .err_range(err_range),
        .warn_nsop(warn_nsop),
        .err_t1(err_t1), .err_ovf(err_ovf), .err_clr(1'b0)
    );

    // ------------------------------------------------------------ stimulus
    reg [7:0] cs [0:(1<<22)-1];
    integer   cs_len;
    integer   stall, seed, nblk, expect_err, dbg, any_end;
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

    // DCI flags vs the model; returns the number of problems
    function automatic integer check_dci();
        if (!want_dci) return 0;
        if (!dci_done) begin
            $display("FAIL dci_done not set");
            return 1;
        end
        if (dci_viol != exp_viol || (want_dciw && dci_warn != exp_warn[2:0])) begin
            $display("FAIL dci_viol=%07h dci_warn=%0h, model %07h %0h (diff %07h)", dci_viol, dci_warn,
                     exp_viol, exp_warn, dci_viol ^ exp_viol);
            return 1;
        end
        $display("dci ok: viol=%07h warn=%0h err=%0d", dci_viol, dci_warn, dci_err);
        return 0;
    endfunction

    task automatic check_results();
        if (dci_only != 0) begin
            if (check_dci() == 0)
                $display("PASS dci %0s: viol=%07h warn=%0h (parse=%0d/%0d t2=%0d/%0d) cycles=%0d", f_j2k,
                         dci_viol, dci_warn, err_parse, err_parse_code, err_t2, err_t2_code, cycles);
            return;
        end
        if (any_end != 0) begin
            // robustness run: any clean end (done or an error flag) passes
            $display("PASS terminated: parse=%0d/%0d t2=%0d/%0d t1=%0d range=%0d ovf=%0d blocks=%0d cycles=%0d",
                     err_parse, err_parse_code, err_t2, err_t2_code, err_t1, err_range, err_ovf,
                     blocks, cycles);
            return;
        end
            if (expect_err != 0) begin
                if (check_dci() != 0) return;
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

            nexp = 0; nbad = check_dci();
            if (want_nsopw && warn_nsop != exp_nsopw) begin
                $display("warn_nsop=%0d, model %0d", warn_nsop, exp_nsopw);
                nbad = nbad + 1;
            end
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
            if ($value$plusargs("QUANT=%s", f_quant)) begin
                // parameters published to dequant/pixel_out vs tools/j2kref
                fd = $fopen(f_quant, "r");
                if (fd == 0) $fatal(1, "cannot open %0s", f_quant);
                void'($fscanf(fd, "%d %d %d %d %d %d", q_w, q_h, q_nc, q_nl, q_rev, q_mct));
                if (q_w != cfg_width || q_h != cfg_height || q_nc != cfg_ncomp || q_nl != cfg_nl ||
                    q_rev != cfg_rev || q_mct != cfg_mct) begin
                    $display("cfg mismatch: %0d %0d %0d %0d %0d %0d", cfg_width, cfg_height, cfg_ncomp,
                             cfg_nl, cfg_rev, cfg_mct);
                    nbad = nbad + 1;
                end
                for (c = 0; c < q_nc; c = c + 1) begin
                    void'($fscanf(fd, "%d %d", q_p, q_s));
                    if (q_p != cfg_prec[c*5 +: 5] || q_s != cfg_signed[c]) begin
                        $display("cfg mismatch: comp %0d precision/sign", c);
                        nbad = nbad + 1;
                    end
                end
                while ($fscanf(fd, "%d %d %d", b, q_e, q_m) == 3)
                    if (q_e != cfg_expn[b*5 +: 5] || q_m != cfg_mant[b*11 +: 11]) begin
                        $display("cfg mismatch: band %0d expn %0d mant %0d, exp %0d %0d", b,
                                 cfg_expn[b*5 +: 5], cfg_mant[b*11 +: 11], q_e, q_m);
                        nbad = nbad + 1;
                    end
                $fclose(fd);
            end
            if (nblk >= 0 && blocks != nblk) begin
                $display("blocks stored %0d, expected %0d", blocks, nblk);
                nbad = nbad + 1;
            end
            if (err_t1 || err_range) $display("note: err_t1=%0d err_range=%0d", err_t1, err_range);
            if (nbad == 0)
                $display("PASS %0s: %0dx%0d ncomp=%0d nl=%0d %0s, %0d blocks, %0d words, ovf=%0d, nsopw=%0d, %0d cycles",
                         f_j2k, cfg_width, cfg_height, cfg_ncomp, cfg_nl, cfg_rev ? "5/3" : "9/7",
                         blocks, nexp, err_ovf, warn_nsop, cycles);
            else
                $display("FAIL %0s: %0d problems", f_j2k, nbad);
    endtask

    integer fd, rc, c, b;
    reg [31:0] base_v, rw_v;
    reg [63:0] a_v;
    reg [AVW-1:0] w_v;
    integer nexp, nbad;
    integer q_w, q_h, q_nc, q_nl, q_rev, q_mct, q_p, q_s, q_e, q_m;
    string f_quant;
    integer want_dci, want_dciw, dci_only, err_wait, want_nsopw;
    reg [31:0] exp_nsopw;
    reg [31:0] exp_viol, exp_warn;

    initial begin
        stall = 0; seed = 1; nblk = -1; expect_err = 0; dbg = 0;
        void'($value$plusargs("DBG=%d", dbg));
        any_end = 0;
        void'($value$plusargs("ANY_END=%d", any_end));
        nwrites = 0; blocks = 0;
        void'($value$plusargs("STALL=%d", stall));
        void'($value$plusargs("SEED=%d", seed));
        void'($value$plusargs("NBLK=%d", nblk));
        void'($value$plusargs("EXPECT_ERR=%d", expect_err));
        want_dci  = $value$plusargs("DCI=%h", exp_viol);
        want_dciw = $value$plusargs("DCIW=%h", exp_warn);
        want_nsopw = $value$plusargs("NSOPW=%d", exp_nsopw);
        dci_only  = 0;
        void'($value$plusargs("DCI_ONLY=%d", dci_only));
        lim_frame = 32'd1302083;
        lim_comp  = 32'd1041666;
        void'($value$plusargs("LIMF=%d", lim_frame));
        void'($value$plusargs("LIMC=%d", lim_comp));
        err_wait  = 0;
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
            if (err_parse || err_t2) begin
                // the front end drains the rest of the stream for the DCI checker
                if (dci_done || want_dci == 0) break;
                err_wait = err_wait + 1;
                if (err_wait > 50 * cs_len + 10000) break;
                continue;
            end
            if (t2_done && !t1_busy && (nblk < 0 || blocks >= nblk) && (dci_done || want_dci == 0)) begin
                idle = idle + 1;
                if (idle > 200) break;
            end else begin
                idle = 0;
            end
            if (cycles > 50000000) begin
                $display("FAIL timeout: blocks=%0d", blocks);
                $finish;
            end
        end

        check_results();
        $finish;
    end
endmodule

`default_nettype wire
