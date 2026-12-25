`default_nettype none
module imem_props (
    input wire       clk,
    input wire       rst_n,
    input wire       we,
    input wire [2:0] waddr,
    input wire [15:0] wdata,
    input wire [2:0] raddr
);
    wire [15:0] rd_latch, rd_ff;
    pemu_imem    #(.AW(3)) u_latch (.clk(clk), .rst_n(rst_n), .we(we), .waddr(waddr),
                                    .wdata(wdata), .raddr(raddr), .rdata(rd_latch));
    pemu_imem_ff #(.AW(3)) u_ff    (.clk(clk), .rst_n(rst_n), .we(we), .waddr(waddr),
                                    .wdata(wdata), .raddr(raddr), .rdata(rd_ff));

    // synchronous environment: the clock toggles every global step, inputs only change
    // right after a rising edge (they come from flops in the host SPI block)
    reg past_valid = 1'b0;
    always @($global_clock) past_valid <= 1'b1;
    always @($global_clock) if (past_valid) begin
        assume (clk == !$past(clk));
        if (!$rose(clk)) assume ($stable(we) && $stable(waddr) && $stable(wdata) && $stable(rst_n));
    end
    // reset during the first cycle; both models start with identical contents (in silicon the
    // contents are undefined; the test is that every *written* word reads back identically)
    always @(*) if (!past_valid) assume (!rst_n && clk);

    // contents are undefined at power-up (and differ between the two models here): compare
    // every word that has been written since the start
    reg [7:0] written = 8'h00;
    // the host SPI block never strobes `we` while in reset
    always @(*) if (!rst_n) assume (!we);
    always @(posedge clk) if (we) written[waddr] <= 1'b1;
    always @($global_clock) if (past_valid && !clk && written[raddr]) assert (rd_latch == rd_ff);

    reg [3:0] nw = 0;
    always @(posedge clk) if (we) nw <= nw + 1'b1;
    always @(*) cover (past_valid && !clk && nw == 4'd3 && rd_latch != 16'h0000 && raddr == 3'd5);
endmodule
