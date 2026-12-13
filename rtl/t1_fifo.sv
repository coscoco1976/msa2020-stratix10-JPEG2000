`default_nettype none

// Synchronous FIFO, first word fall-through: RAM with a registered read (M20K)
// plus an output register. 2^AW entries in the RAM, one more in the register.
module t1_fifo #(
    parameter integer W  = 8,
    parameter integer AW = 11
) (
    input  wire          clk,
    input  wire          rst,
    input  wire          push,
    input  wire [W-1:0]  din,
    output wire          full,
    output wire [AW:0]   free,        // free RAM entries
    input  wire          pop,         // only while dvalid
    output reg  [W-1:0]  dout,
    output reg           dvalid,
    output wire          nonempty
);
    localparam integer DEPTH = 1 << AW;
    reg [W-1:0]  mem [0:DEPTH-1];
    reg [AW-1:0] wp, rp;
    reg [AW:0]   cnt;                 // entries in the RAM
    wire         rd = (cnt != '0) && (!dvalid || pop);

    assign full     = (cnt == DEPTH[AW:0]);
    assign free     = DEPTH[AW:0] - cnt;
    assign nonempty = (cnt != '0) || dvalid;

    always @(posedge clk) begin
        if (push) mem[wp] <= din;
        if (rd) dout <= mem[rp];
    end
    always @(posedge clk) begin
        if (rst) begin
            wp <= '0; rp <= '0; cnt <= '0; dvalid <= 1'b0;
        end else begin
            if (push) wp <= wp + 1'b1;
            if (rd) rp <= rp + 1'b1;
            cnt <= cnt + {{AW{1'b0}}, push} - {{AW{1'b0}}, rd};
            if (rd) dvalid <= 1'b1;
            else if (pop) dvalid <= 1'b0;
        end
    end
endmodule

`default_nettype wire
