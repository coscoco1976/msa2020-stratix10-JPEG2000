`default_nettype none

// Tier-1/MQ integration boundary (stage 0).
// This module deliberately fails closed until the JPEG 2000 MQ state machine,
// context adaptation table, byte-stuffing and coding-pass sequencer are implemented
// and verified. It is not a decoder and must not be used to process image data.
// The stable interface allows the Tier-2/Tier-1 pipeline and testbench to be wired
// without silently treating unsupported code-blocks as valid coefficients.
module mq_tier1_decoder #(
    parameter COEFF_W = 16,
    parameter MAX_COEFFS = 1024
) (
    input  wire                    clk,
    input  wire                    rst,
    input  wire                    start,
    input  wire [15:0]             codeblock_bytes,
    input  wire [7:0]              codeblock_data,
    input  wire                    codeblock_valid,
    output wire                    codeblock_ready,
    input  wire                    codeblock_last,
    output reg                     coeff_valid,
    input  wire                    coeff_ready,
    output reg signed [COEFF_W-1:0] coeff_data,
    output reg [$clog2(MAX_COEFFS)-1:0] coeff_index,
    output reg                     busy,
    output reg                     done,
    output reg                     error
);
    // Input is intentionally not accepted until a verified MQ/Tier-1 core exists.
    assign codeblock_ready = 1'b0;
    always @(posedge clk) begin
        if (rst) begin
            coeff_valid <= 1'b0;
            coeff_data <= {COEFF_W{1'b0}};
            coeff_index <= {($clog2(MAX_COEFFS)){1'b0}};
            busy <= 1'b0;
            done <= 1'b0;
            error <= 1'b0;
        end else begin
            coeff_valid <= 1'b0;
            done <= 1'b0;
            if (start && !busy) begin
                // Explicit unsupported status; never fabricate a decoded block.
                error <= 1'b1;
                busy <= 1'b0;
                done <= 1'b1;
            end
        end
    end

    // Keep unused stream fields visible to lint without changing behavior.
    wire unused_inputs = ^{codeblock_bytes, codeblock_data, codeblock_valid,
                           codeblock_last, coeff_ready};
endmodule

`default_nettype wire
