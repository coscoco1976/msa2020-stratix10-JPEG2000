`default_nettype none

// Tier-2 packet-header bring-up parser.
// Current implementation recognizes JPEG 2000 empty packets only: packet-present
// bit = 0 followed by zero byte-alignment padding. A non-empty packet is rejected
// explicitly; tag trees, code-block inclusion, pass counts, Lblock, and body lengths
// are not implemented in this stage.
module tier2_packet_parser (
    input  wire       clk,
    input  wire       rst,
    input  wire       packet_start,
    input  wire [7:0] header_byte,
    input  wire       header_valid,
    output wire       header_ready,
    input  wire       header_last,
    output reg        packet_done,
    output reg        packet_empty,
    output reg        error
);
    localparam [1:0] ST_IDLE = 2'd0;
    localparam [1:0] ST_HEADER = 2'd1;
    localparam [1:0] ST_DONE = 2'd2;
    localparam [1:0] ST_ERROR = 2'd3;
    reg [1:0] state;

    assign header_ready = (state == ST_HEADER);

    always @(posedge clk) begin
        if (rst) begin
            state <= ST_IDLE;
            packet_done <= 1'b0;
            packet_empty <= 1'b0;
            error <= 1'b0;
        end else begin
            packet_done <= 1'b0;
            case (state)
                ST_IDLE: if (packet_start) begin
                    packet_empty <= 1'b0;
                    error <= 1'b0;
                    state <= ST_HEADER;
                end
                ST_HEADER: if (header_valid && header_ready) begin
                    if (!header_byte[7]) begin
                        // Empty packet: one zero bit then zero padding to byte boundary.
                        if (header_byte[6:0] == 7'd0 && header_last) begin
                            packet_empty <= 1'b1;
                            packet_done <= 1'b1;
                            state <= ST_DONE;
                        end else begin
                            error <= 1'b1;
                            state <= ST_ERROR;
                        end
                    end else begin
                        // Non-empty packet requires tag-tree and code-block parsing.
                        error <= 1'b1;
                        state <= ST_ERROR;
                    end
                end
                ST_DONE: if (packet_start) begin
                    packet_empty <= 1'b0;
                    state <= ST_HEADER;
                end else state <= ST_IDLE;
                ST_ERROR: if (packet_start) begin
                    error <= 1'b0;
                    packet_empty <= 1'b0;
                    state <= ST_HEADER;
                end
                default: state <= ST_ERROR;
            endcase
        end
    end
endmodule

`default_nettype wire
