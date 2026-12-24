// 64x16 latch memory (DFFRAM-style): one shared input register for write
// data, per-word latch enable = clock-gated decoded write strobe
// (generated here with a plain AND of a registered strobe and ~clk, i.e.
// the latch is transparent in the low phase after the data register
// captured). Asynchronous read via mux tree. For area estimation only;
// a real implementation should use the ICG cell (sg13cmos5l_lgcp_1) for
// the word enables and be checked carefully in STA.
`default_nettype none
module mem_latch #(parameter D=64, W=16, A=6) (
    input wire clk, input wire we, input wire [A-1:0] waddr, input wire [W-1:0] wdata,
    input wire [A-1:0] raddr, output wire [W-1:0] rdata);
    reg [W-1:0] wd_q; reg [A-1:0] wa_q; reg we_q;
    always @(posedge clk) begin wd_q <= wdata; wa_q <= waddr; we_q <= we; end
    reg [W-1:0] m [0:D-1];
    genvar i;
    generate for (i=0;i<D;i=i+1) begin: g
        wire gate = we_q & (wa_q == i) & ~clk;
        always @* if (gate) m[i] = wd_q;   // inferred latch
    end endgenerate
    assign rdata = m[raddr];
endmodule
