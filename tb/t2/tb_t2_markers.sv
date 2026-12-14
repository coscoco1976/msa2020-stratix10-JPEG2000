`timescale 1ns/1ps
`default_nettype none

// Directed test of the SOP / EPH handling in tier2_packet_parser.
//
// One 32x32 component, NL 0, one precinct: one packet with one code-block.
// The hand-made header starts with 0xFF (present, included, zero bit-planes 0,
// 36 passes), which OpenJPEG streams never produce: it is the path where the
// SOP look-ahead hands a 0xFF header byte back to the bit reader. Header bits:
//   1 1 1 | 1111 11110 (passes 36) | 0 (Lblock 3) | 00000011 (length 3, 8 bits)
//   bytes FF 70 0C, then 3 body bytes 12 34 56.
// Each case runs on a fresh reset and checks the command, the body bytes and
// the error / warning flags.
module tb_t2_markers;
    reg clk = 1'b0;
    always #5 clk = ~clk;
    reg rst;

    reg        cfg_valid, cfg_sop, cfg_eph;
    reg [7:0]  mem [0:63];
    integer    n, rd;
    wire       t_ready;
    wire       t_valid = (rd < n);
    wire [7:0] t_data  = mem[rd[5:0]];

    wire       cmd_valid;
    wire [5:0] cmd_w, cmd_h;
    wire [1:0] cmd_orient, cmd_comp;
    wire [4:0] cmd_numbps, cmd_bidx;
    wire [7:0] cmd_npasses;
    wire [15:0] cmd_nbytes;
    wire [2:0] cmd_res;
    wire [6:0] cmd_cbx, cmd_cby;
    wire [7:0] o_data;
    wire       o_valid;
    wire       done, error, err_range, warn_nsop, pkt_start;
    wire [7:0] err_code;
    wire [1:0] pkt_comp;
    wire [2:0] pkt_res;

    // expn of band 0 = 8, guard 2: numbps = 10 - zbp
    wire [19*5-1:0]  expn = {{18{5'd0}}, 5'd8};
    wire [8*13-1:0]  poc  = {{7{13'd0}}, 13'b000_01_00_001_000};

    tier2_packet_parser #(.MAXCB(64), .MAX_DESC(64)) dut (
        .clk(clk), .rst(rst),
        .cfg_valid(cfg_valid), .cfg_width(16'd32), .cfg_height(16'd32), .cfg_ncomp(2'd1),
        .cfg_nl(3'd0), .cfg_guard(3'd2), .cfg_expn(expn), .cfg_pp({7{8'hFF}}),
        .cfg_npoc(4'd1), .cfg_poc(poc), .cfg_sop(cfg_sop), .cfg_eph(cfg_eph),
        .t_data(t_data), .t_valid(t_valid), .t_ready(t_ready), .t_eoc(1'b1),
        .cmd_valid(cmd_valid), .cmd_ready(1'b1), .cmd_w(cmd_w), .cmd_h(cmd_h),
        .cmd_orient(cmd_orient), .cmd_numbps(cmd_numbps), .cmd_npasses(cmd_npasses),
        .cmd_nbytes(cmd_nbytes), .cmd_comp(cmd_comp), .cmd_res(cmd_res), .cmd_bidx(cmd_bidx),
        .cmd_cbx(cmd_cbx), .cmd_cby(cmd_cby),
        .o_data(o_data), .o_valid(o_valid), .o_ready(1'b1),
        .done(done), .error(error), .err_code(err_code), .err_range(err_range),
        .warn_nsop(warn_nsop), .pkt_start(pkt_start), .pkt_comp(pkt_comp), .pkt_res(pkt_res)
    );

    always @(posedge clk) if (!rst && t_valid && t_ready) rd <= rd + 1;

    integer nb, ncmd, nbad;
    reg [7:0] body [0:7];
    always @(posedge clk) begin
        if (rst) begin
            nb <= 0; ncmd <= 0;
        end else begin
            if (o_valid) begin body[nb[2:0]] <= o_data; nb <= nb + 1; end
            if (cmd_valid) begin
                ncmd <= ncmd + 1;
                if (cmd_npasses != 8'd36 || cmd_nbytes != 16'd3 || cmd_numbps != 5'd10 ||
                    cmd_w != 6'd32 || cmd_h != 6'd32) begin
                    $display("FAIL cmd npasses=%0d nbytes=%0d numbps=%0d w=%0d h=%0d",
                             cmd_npasses, cmd_nbytes, cmd_numbps, cmd_w, cmd_h);
                    nbad = nbad + 1;
                end
            end
        end
    end

    task automatic put(input [7:0] b);
        mem[n[5:0]] = b; n = n + 1;
    endtask
    task automatic sop(input [15:0] nsop);
        put(8'hFF); put(8'h91); put(8'h00); put(8'h04); put(nsop[15:8]); put(nsop[7:0]);
    endtask
    task automatic hdr;
        put(8'hFF); put(8'h70); put(8'h0C);
    endtask
    task automatic bdy;
        put(8'h12); put(8'h34); put(8'h56);
    endtask

    // run one case: expect err (0 = none) and warn
    task automatic run(input string name, input s, input e, input integer exp_err, input exp_warn);
        integer t;
        cfg_sop = s; cfg_eph = e;
        rst = 1'b1; cfg_valid = 1'b0; rd = 0;
        repeat (3) @(posedge clk);
        rst = 1'b0;
        @(posedge clk); cfg_valid = 1'b1;
        for (t = 0; t < 2000 && !done && !error; t = t + 1) @(posedge clk);
        @(posedge clk);
        if (exp_err != 0) begin
            if (!error || err_code != exp_err[7:0]) begin
                $display("FAIL %0s: error=%0d code=%0d, expected code %0d", name, error, err_code, exp_err);
                nbad = nbad + 1;
            end else
                $display("ok   %0s: error code %0d", name, err_code);
        end else if (!done || error || ncmd != 1 || nb != 3 || body[0] != 8'h12 || body[1] != 8'h34 ||
                     body[2] != 8'h56 || warn_nsop != exp_warn || rd != n) begin
            $display("FAIL %0s: done=%0d error=%0d/%0d cmds=%0d bytes=%0d warn=%0d taken=%0d/%0d",
                     name, done, error, err_code, ncmd, nb, warn_nsop, rd, n);
            nbad = nbad + 1;
        end else
            $display("ok   %0s: warn_nsop=%0d", name, warn_nsop);
    endtask

    initial begin
        nbad = 0;
        n = 0; sop(16'd0); hdr; put(8'hFF); put(8'h92); bdy;  run("SOP+EPH", 1, 1, 0, 0);
        n = 0; sop(16'd7); hdr; put(8'hFF); put(8'h92); bdy;  run("Nsop out of sequence", 1, 1, 0, 1);
        n = 0; hdr; bdy;                                     run("SOP bit, no SOP, header FF", 1, 0, 0, 0);
        n = 0; hdr; bdy;                                     run("no bits, header FF", 0, 0, 0, 0);
        n = 0; hdr; put(8'hFF); put(8'h92); bdy;             run("EPH only", 0, 1, 0, 0);
        n = 0; sop(16'd0); hdr; bdy;                         run("SOP, bit off", 0, 0, 6, 0);
        n = 0; put(8'hFF); put(8'h91); put(8'h00); put(8'h05); put(8'h00); put(8'h00); hdr; bdy;
                                                             run("Lsop 5", 1, 0, 6, 0);
        n = 0; hdr; bdy;                                     run("EPH bit, EPH missing", 0, 1, 7, 0);
        n = 0; hdr; put(8'hFF); put(8'h92); bdy;             run("EPH, bit off", 0, 0, 8, 0);
        n = 0; put(8'hFF); put(8'hF0); put(8'h0C); bdy;      run("marker in header", 1, 0, 5, 0);
        n = 0; sop(16'd0); hdr; put(8'hFF); put(8'h92); bdy; put(8'h00);
                                                             run("SOP+EPH, trailing byte", 1, 1, 0, 0);
        if (nbad == 0) $display("PASS tb_t2_markers");
        else $display("FAIL tb_t2_markers: %0d problems", nbad);
        $finish;
    end
endmodule

`default_nettype wire
