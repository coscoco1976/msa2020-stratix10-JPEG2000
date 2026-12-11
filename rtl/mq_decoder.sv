`default_nettype none

// JPEG 2000 MQ arithmetic decoder (ITU-T T.800 Annex C, software conventions).
//
// One code-block segment at a time: `init` loads the segment length, resets the
// 19 contexts (ZC0=4, RL=3, UNIFORM=46, all others 0, MPS=0) and runs INITDEC.
// Segment bytes arrive in order on s_*; reading past the segment end returns
// 0xFF as the standard requires. `finish` drains any bytes the decoder did not
// consume so the upstream stream stays aligned with the next code-block.
//
// Decisions: assert dec_req with dec_cx while `ready`; dec_ack pulses with
// dec_bit one cycle later when no renormalisation is needed, otherwise after
// the renormalisation (shifts several bits per cycle, one BYTEIN per cycle).
// Bit-exact with tools/j2kref/j2kref.py MQDecoder.
module mq_decoder (
    input  wire        clk,
    input  wire        rst,

    input  wire        init,
    input  wire [15:0] seg_bytes,

    input  wire [7:0]  s_data,
    input  wire        s_valid,
    output wire        s_ready,

    output wire        ready,
    input  wire        dec_req,
    input  wire [4:0]  dec_cx,
    output reg         dec_ack,
    output reg         dec_bit,

    input  wire        finish,
    output reg         finished
);
    localparam [2:0] S_IDLE   = 3'd0;  // not initialised
    localparam [2:0] S_INIT0  = 3'd1;  // load B = byte 0
    localparam [2:0] S_INIT1  = 3'd2;  // BYTEIN, then C <<= 7
    localparam [2:0] S_READY  = 3'd3;
    localparam [2:0] S_RENORM = 3'd4;
    localparam [2:0] S_DRAIN  = 3'd5;

    reg [2:0]  state;
    reg [15:0] A;
    reg [31:0] C;
    reg [3:0]  CT;
    reg [7:0]  B;
    reg [7:0]  NB;
    reg        nb_valid;
    reg [15:0] remaining;      // segment bytes not yet pulled from s_*
    reg [5:0]  cx_idx [0:18];
    reg        cx_mps [0:18];
    reg        pend_bit;

    // Next byte: a real byte, or 0xFF once the segment is exhausted.
    wire       nb_avail = nb_valid || (remaining == 16'd0);
    wire [7:0] nb_val   = nb_valid ? NB : 8'hFF;

    assign s_ready = (remaining != 16'd0) && (state != S_IDLE) && (!nb_valid || state == S_DRAIN);
    assign ready   = (state == S_READY) && !dec_ack;

    // Qe table: {qe[15:0], nmps[5:0], nlps[5:0], switch}
    function [28:0] qe_row(input [5:0] i);
        case (i)
            6'd0:  qe_row = {16'h5601, 6'd1,  6'd1,  1'b1};
            6'd1:  qe_row = {16'h3401, 6'd2,  6'd6,  1'b0};
            6'd2:  qe_row = {16'h1801, 6'd3,  6'd9,  1'b0};
            6'd3:  qe_row = {16'h0AC1, 6'd4,  6'd12, 1'b0};
            6'd4:  qe_row = {16'h0521, 6'd5,  6'd29, 1'b0};
            6'd5:  qe_row = {16'h0221, 6'd38, 6'd33, 1'b0};
            6'd6:  qe_row = {16'h5601, 6'd7,  6'd6,  1'b1};
            6'd7:  qe_row = {16'h5401, 6'd8,  6'd14, 1'b0};
            6'd8:  qe_row = {16'h4801, 6'd9,  6'd14, 1'b0};
            6'd9:  qe_row = {16'h3801, 6'd10, 6'd14, 1'b0};
            6'd10: qe_row = {16'h3001, 6'd11, 6'd17, 1'b0};
            6'd11: qe_row = {16'h2401, 6'd12, 6'd18, 1'b0};
            6'd12: qe_row = {16'h1C01, 6'd13, 6'd20, 1'b0};
            6'd13: qe_row = {16'h1601, 6'd29, 6'd21, 1'b0};
            6'd14: qe_row = {16'h5601, 6'd15, 6'd14, 1'b1};
            6'd15: qe_row = {16'h5401, 6'd16, 6'd14, 1'b0};
            6'd16: qe_row = {16'h5101, 6'd17, 6'd15, 1'b0};
            6'd17: qe_row = {16'h4801, 6'd18, 6'd16, 1'b0};
            6'd18: qe_row = {16'h3801, 6'd19, 6'd17, 1'b0};
            6'd19: qe_row = {16'h3401, 6'd20, 6'd18, 1'b0};
            6'd20: qe_row = {16'h3001, 6'd21, 6'd19, 1'b0};
            6'd21: qe_row = {16'h2801, 6'd22, 6'd19, 1'b0};
            6'd22: qe_row = {16'h2401, 6'd23, 6'd20, 1'b0};
            6'd23: qe_row = {16'h2201, 6'd24, 6'd21, 1'b0};
            6'd24: qe_row = {16'h1C01, 6'd25, 6'd22, 1'b0};
            6'd25: qe_row = {16'h1801, 6'd26, 6'd23, 1'b0};
            6'd26: qe_row = {16'h1601, 6'd27, 6'd24, 1'b0};
            6'd27: qe_row = {16'h1401, 6'd28, 6'd25, 1'b0};
            6'd28: qe_row = {16'h1201, 6'd29, 6'd26, 1'b0};
            6'd29: qe_row = {16'h1101, 6'd30, 6'd27, 1'b0};
            6'd30: qe_row = {16'h0AC1, 6'd31, 6'd28, 1'b0};
            6'd31: qe_row = {16'h09C1, 6'd32, 6'd29, 1'b0};
            6'd32: qe_row = {16'h08A1, 6'd33, 6'd30, 1'b0};
            6'd33: qe_row = {16'h0521, 6'd34, 6'd31, 1'b0};
            6'd34: qe_row = {16'h0441, 6'd35, 6'd32, 1'b0};
            6'd35: qe_row = {16'h02A1, 6'd36, 6'd33, 1'b0};
            6'd36: qe_row = {16'h0221, 6'd37, 6'd34, 1'b0};
            6'd37: qe_row = {16'h0141, 6'd38, 6'd35, 1'b0};
            6'd38: qe_row = {16'h0111, 6'd39, 6'd36, 1'b0};
            6'd39: qe_row = {16'h0085, 6'd40, 6'd37, 1'b0};
            6'd40: qe_row = {16'h0049, 6'd41, 6'd38, 1'b0};
            6'd41: qe_row = {16'h0025, 6'd42, 6'd39, 1'b0};
            6'd42: qe_row = {16'h0015, 6'd43, 6'd40, 1'b0};
            6'd43: qe_row = {16'h0009, 6'd44, 6'd41, 1'b0};
            6'd44: qe_row = {16'h0005, 6'd45, 6'd42, 1'b0};
            6'd45: qe_row = {16'h0001, 6'd45, 6'd43, 1'b0};
            default: qe_row = {16'h5601, 6'd46, 6'd46, 1'b0};
        endcase
    endfunction

    // Leading zeros of A (A != 0): number of shifts until A[15] = 1.
    function [3:0] lz16(input [15:0] a);
        integer k;
        reg found;
        begin
            lz16 = 4'd15;
            found = 1'b0;
            for (k = 15; k >= 0; k = k - 1)
                if (!found && a[k]) begin
                    lz16 = 4'd15 - k[3:0];
                    found = 1'b1;
                end
        end
    endfunction

    // Decision datapath (combinational, for the context in dec_cx).
    wire [5:0]  d_idx  = cx_idx[dec_cx];
    wire        d_mps  = cx_mps[dec_cx];
    wire [28:0] d_row  = qe_row(d_idx);
    wire [15:0] d_qe   = d_row[28:13];
    wire [5:0]  d_nmps = d_row[12:7];
    wire [5:0]  d_nlps = d_row[6:1];
    wire        d_sw   = d_row[0];
    wire [15:0] d_a1   = A - d_qe;
    wire        d_lps_interval = (C[31:16] < d_qe);
    wire        d_a1_lt_qe = (d_a1 < d_qe);

    wire [3:0]  r_lz    = lz16(A);
    wire [3:0]  r_shift = (r_lz < CT) ? r_lz : CT;
    integer i;

    always @(posedge clk) begin
        if (rst) begin
            state <= S_IDLE;
            A <= 16'd0;
            C <= 32'd0;
            CT <= 4'd0;
            B <= 8'd0;
            NB <= 8'd0;
            nb_valid <= 1'b0;
            remaining <= 16'd0;
            dec_ack <= 1'b0;
            dec_bit <= 1'b0;
            finished <= 1'b0;
            pend_bit <= 1'b0;
            for (i = 0; i < 19; i = i + 1) begin
                cx_idx[i] <= 6'd0;
                cx_mps[i] <= 1'b0;
            end
        end else begin
            dec_ack <= 1'b0;
            finished <= 1'b0;

            if (s_valid && s_ready) begin
                NB <= s_data;
                nb_valid <= (state != S_DRAIN);  // drained bytes are dropped
                remaining <= remaining - 16'd1;
            end

            if (init) begin
                state <= S_INIT0;
                remaining <= seg_bytes;
                nb_valid <= 1'b0;
                for (i = 0; i < 19; i = i + 1) begin
                    cx_idx[i] <= (i == 0) ? 6'd4 : (i == 17) ? 6'd3 : (i == 18) ? 6'd46 : 6'd0;
                    cx_mps[i] <= 1'b0;
                end
            end else begin
                case (state)
                    S_INIT0: if (nb_avail) begin
                        B <= nb_val;
                        C <= {8'd0, nb_val, 16'd0};
                        if (nb_valid) nb_valid <= 1'b0;
                        state <= S_INIT1;
                    end
                    S_INIT1: if (nb_avail) begin
                        // BYTEIN, then C <<= 7, CT -= 7, A = 0x8000
                        if (B == 8'hFF) begin
                            if (nb_val > 8'h8F) begin
                                C <= (C + 32'h0000FF00) << 7;
                                CT <= 4'd1;
                            end else begin
                                B <= nb_val;
                                if (nb_valid) nb_valid <= 1'b0;
                                C <= (C + {15'd0, nb_val, 9'd0}) << 7;
                                CT <= 4'd0;
                            end
                        end else begin
                            B <= nb_val;
                            if (nb_valid) nb_valid <= 1'b0;
                            C <= (C + {16'd0, nb_val, 8'd0}) << 7;
                            CT <= 4'd1;
                        end
                        A <= 16'h8000;
                        state <= S_READY;
                    end
                    S_READY: begin
                        if (finish) begin
                            state <= S_DRAIN;
                        end else if (dec_req && !dec_ack) begin
                            if (d_lps_interval) begin
                                // LPS interval: A = Qe, always renormalise
                                if (d_a1_lt_qe) begin
                                    pend_bit <= d_mps;
                                    cx_idx[dec_cx] <= d_nmps;
                                end else begin
                                    pend_bit <= !d_mps;
                                    if (d_sw) cx_mps[dec_cx] <= !d_mps;
                                    cx_idx[dec_cx] <= d_nlps;
                                end
                                A <= d_qe;
                                state <= S_RENORM;
                            end else begin
                                C <= C - {d_qe, 16'd0};
                                A <= d_a1;
                                if (!d_a1[15]) begin
                                    if (d_a1_lt_qe) begin
                                        pend_bit <= !d_mps;
                                        if (d_sw) cx_mps[dec_cx] <= !d_mps;
                                        cx_idx[dec_cx] <= d_nlps;
                                    end else begin
                                        pend_bit <= d_mps;
                                        cx_idx[dec_cx] <= d_nmps;
                                    end
                                    state <= S_RENORM;
                                end else begin
                                    dec_bit <= d_mps;
                                    dec_ack <= 1'b1;
                                end
                            end
                        end
                    end
                    S_RENORM: begin
                        if (CT == 4'd0) begin
                            if (nb_avail) begin
                                if (B == 8'hFF) begin
                                    if (nb_val > 8'h8F) begin
                                        C <= C + 32'h0000FF00;
                                        CT <= 4'd8;
                                    end else begin
                                        B <= nb_val;
                                        if (nb_valid) nb_valid <= 1'b0;
                                        C <= C + {15'd0, nb_val, 9'd0};
                                        CT <= 4'd7;
                                    end
                                end else begin
                                    B <= nb_val;
                                    if (nb_valid) nb_valid <= 1'b0;
                                    C <= C + {16'd0, nb_val, 8'd0};
                                    CT <= 4'd8;
                                end
                            end
                        end else begin
                            A <= A << r_shift;
                            C <= C << r_shift;
                            CT <= CT - r_shift;
                            if (r_shift == r_lz) begin
                                dec_bit <= pend_bit;
                                dec_ack <= 1'b1;
                                state <= S_READY;
                            end
                        end
                    end
                    S_DRAIN: begin
                        if (nb_valid) nb_valid <= 1'b0;
                        if (remaining == 16'd0) begin
                            finished <= 1'b1;
                            state <= S_IDLE;
                        end
                    end
                    default: ;
                endcase
            end
        end
    end
endmodule

`default_nettype wire
