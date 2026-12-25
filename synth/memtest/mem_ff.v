// 64x16 flip-flop memory: synchronous write (host), asynchronous read.
`default_nettype none
module mem_ff #(parameter D=64, W=16, A=6) (
    input wire clk, input wire we, input wire [A-1:0] waddr, input wire [W-1:0] wdata,
    input wire [A-1:0] raddr, output wire [W-1:0] rdata);
    reg [W-1:0] m [0:D-1];
    always @(posedge clk) if (we) m[waddr] <= wdata;
    assign rdata = m[raddr];
endmodule
