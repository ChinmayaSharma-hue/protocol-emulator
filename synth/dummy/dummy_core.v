// Small dummy design used to validate synth/synth.sh and formal/ flows
// before the real PEMU RTL exists. Not part of the chip.
`default_nettype none
module dummy_core (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        en,
    input  wire [7:0]  din,
    output reg  [15:0] count,
    output wire [7:0]  dout
);
    reg [7:0] sh;
    always @(posedge clk or negedge rst_n)
        if (!rst_n) begin count <= 16'd0; sh <= 8'd0; end
        else if (en) begin count <= count + 16'd1; sh <= {sh[6:0], ^din}; end
    assign dout = sh ^ count[7:0];
endmodule
