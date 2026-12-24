// Example formal harness: binds properties to synth/dummy/dummy_core.v.
// Pattern to copy for real PEMU blocks: a wrapper module that instantiates
// the DUT, constrains inputs with assume(), and checks assert()/cover().
`default_nettype none
module dummy_props (
    input wire       clk,
    input wire       rst_n,
    input wire       en,
    input wire [7:0] din
);
    wire [15:0] count;
    wire [7:0]  dout;
    dummy_core dut (.clk(clk), .rst_n(rst_n), .en(en), .din(din), .count(count), .dout(dout));

    reg past_valid = 1'b0;
    always @(posedge clk) past_valid <= 1'b1;

    // start in reset
    always @(*) if (!past_valid) assume (!rst_n);

    always @(posedge clk) if (past_valid && rst_n && $past(rst_n)) begin
        // counter increments by exactly one when enabled, holds otherwise
        if ($past(en)) assert (count == $past(count) + 16'd1);
        else           assert (count == $past(count));
    end
    always @(posedge clk) if (past_valid && !$past(rst_n)) assert (count == 16'd0);

    // reachability: counter can reach 5
    always @(posedge clk) cover (rst_n && count == 16'd5);
endmodule
