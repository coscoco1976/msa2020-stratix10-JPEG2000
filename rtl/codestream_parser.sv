`default_nettype none

// JPEG 2000 codestream header scanner, bring-up stage.
// Parses marker codes and length-delimited marker payloads through SOD, then
// forwards the remaining tile-part bytes unchanged until s_last. This is NOT a
// complete J2K parser: it does not validate marker semantics or locate EOC inside
// entropy-coded data. Unsupported markers are reported to the consumer.
module codestream_parser (
    input  wire       clk,
    input  wire       rst,
    input  wire [7:0] s_data,
    input  wire       s_valid,
    output wire       s_ready,
    input  wire       s_last,

    output reg  [7:0] marker,
    output reg        marker_valid,
    input  wire       marker_ready,
    output reg  [15:0] segment_length,
    output reg        segment_start,

    output reg  [7:0] segment_data,
    output reg        segment_valid,
    input  wire       segment_ready,

    output reg  [7:0] tile_data,
    output reg        tile_valid,
    input  wire       tile_ready,
    output reg        tile_last,

    output reg        done,
    output reg        error
);
    localparam [3:0] ST_SOC_FF   = 4'd0;
    localparam [3:0] ST_SOC_CODE = 4'd1;
    localparam [3:0] ST_MARK_FF  = 4'd2;
    localparam [3:0] ST_MARK_CODE= 4'd3;
    localparam [3:0] ST_LEN_HI   = 4'd4;
    localparam [3:0] ST_LEN_LO   = 4'd5;
    localparam [3:0] ST_SEGMENT  = 4'd6;
    localparam [3:0] ST_EVENT    = 4'd7;
    localparam [3:0] ST_TILE     = 4'd8;
    localparam [3:0] ST_DONE     = 4'd9;
    localparam [3:0] ST_ERROR    = 4'd10;

    localparam [7:0] M_SOC = 8'h4f;
    localparam [7:0] M_SOD = 8'h93;
    localparam [7:0] M_EOC = 8'hd9;
    localparam [7:0] M_EPH = 8'h92;
    localparam [7:0] M_TEM = 8'h01;

    reg [3:0] state;
    reg [15:0] remaining;
    reg [15:0] length_temp;
    reg event_next_state;

    assign s_ready = (state == ST_SOC_FF || state == ST_SOC_CODE ||
                      state == ST_MARK_FF || state == ST_MARK_CODE ||
                      state == ST_LEN_HI || state == ST_LEN_LO ||
                      (state == ST_SEGMENT && (!segment_valid || segment_ready)) ||
                      (state == ST_TILE && (!tile_valid || tile_ready)));

    always @(posedge clk) begin
        if (rst) begin
            state <= ST_SOC_FF;
            marker <= 8'd0;
            marker_valid <= 1'b0;
            segment_length <= 16'd0;
            segment_start <= 1'b0;
            segment_data <= 8'd0;
            segment_valid <= 1'b0;
            tile_data <= 8'd0;
            tile_valid <= 1'b0;
            tile_last <= 1'b0;
            remaining <= 16'd0;
            length_temp <= 16'd0;
            done <= 1'b0;
            error <= 1'b0;
        end else begin
            segment_start <= 1'b0;
            tile_last <= 1'b0;

            if (marker_valid && marker_ready)
                marker_valid <= 1'b0;
            if (segment_valid && segment_ready)
                segment_valid <= 1'b0;
            if (tile_valid && tile_ready) begin
                tile_valid <= 1'b0;
                if (tile_last)
                    state <= ST_DONE;
            end

            case (state)
                ST_SOC_FF: if (s_valid && s_ready) begin
                    if (s_data == 8'hff) state <= ST_SOC_CODE;
                    else begin state <= ST_ERROR; error <= 1'b1; end
                end
                ST_SOC_CODE: if (s_valid && s_ready) begin
                    if (s_data == M_SOC) begin
                        marker <= M_SOC;
                        segment_length <= 16'd0;
                        segment_start <= 1'b1;
                        marker_valid <= 1'b1;
                        state <= ST_EVENT;
                    end else begin state <= ST_ERROR; error <= 1'b1; end
                end
                ST_MARK_FF: if (s_valid && s_ready) begin
                    if (s_data == 8'hff) state <= ST_MARK_CODE;
                    else begin state <= ST_ERROR; error <= 1'b1; end
                end
                ST_MARK_CODE: if (s_valid && s_ready) begin
                    if (s_data == 8'hff) begin
                        // Marker fill byte; remain in marker-code search.
                        state <= ST_MARK_CODE;
                    end else if (s_data == M_SOD || s_data == M_EOC ||
                                 s_data == M_EPH || s_data == M_TEM) begin
                        marker <= s_data;
                        segment_length <= 16'd0;
                        segment_start <= 1'b1;
                        marker_valid <= 1'b1;
                        if (s_data == M_SOD) state <= ST_TILE;
                        else if (s_data == M_EOC) state <= ST_DONE;
                        else state <= ST_EVENT;
                    end else if (s_data >= 8'h30 && s_data != 8'hff) begin
                        // Reserved/invalid marker range is rejected.
                        state <= ST_ERROR;
                        error <= 1'b1;
                    end else begin
                        marker <= s_data;
                        length_temp <= 16'd0;
                        state <= ST_LEN_HI;
                    end
                end
                ST_LEN_HI: if (s_valid && s_ready) begin
                    length_temp[15:8] <= s_data;
                    state <= ST_LEN_LO;
                end
                ST_LEN_LO: if (s_valid && s_ready) begin
                    length_temp[7:0] <= s_data;
                    if ({length_temp[15:8], s_data} < 16'd2) begin
                        state <= ST_ERROR;
                        error <= 1'b1;
                    end else begin
                        segment_length <= {length_temp[15:8], s_data};
                        remaining <= {length_temp[15:8], s_data} - 16'd2;
                        segment_start <= 1'b1;
                        marker_valid <= 1'b1;
                        state <= ({length_temp[15:8], s_data} == 16'd2) ? ST_EVENT : ST_SEGMENT;
                    end
                end
                ST_SEGMENT: if (s_valid && s_ready && (!segment_valid || segment_ready)) begin
                    segment_data <= s_data;
                    segment_valid <= 1'b1;
                    if (remaining == 16'd1) state <= ST_EVENT;
                    remaining <= remaining - 16'd1;
                end
                ST_EVENT: begin
                    if (!marker_valid || marker_ready) state <= ST_MARK_FF;
                end
                ST_TILE: if (s_valid && s_ready && (!tile_valid || tile_ready)) begin
                    tile_data <= s_data;
                    tile_valid <= 1'b1;
                    tile_last <= s_last;
                    if (s_last) state <= ST_DONE;
                end
                ST_DONE: done <= 1'b1;
                ST_ERROR: error <= 1'b1;
                default: begin state <= ST_ERROR; error <= 1'b1; end
            endcase
        end
    end
endmodule

`default_nettype wire
