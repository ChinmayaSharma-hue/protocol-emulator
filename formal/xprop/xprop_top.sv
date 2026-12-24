// Composed-chip miter, bounded smoke test (see xprop.sby): real host SPI, real IMEM (FF model,
// arbitrary power-up contents in each copy), 4 cores.  Pads must agree once reset has been
// held for 2 cycles (input synchroniser has no reset), as long as no core executes an IMEM
// word that was never written -- with EN=0 after reset that cannot happen within the bound
// unless the host enables a core, which needs a full SPI frame (> depth).
`default_nettype none
module xprop_top (
    input wire       clk,
    input wire       rst_n,
    input wire [7:0] ui_in,
    input wire [7:0] uio_in
);
    wire [7:0] uo_a, uio_out_a, uio_oe_a, uo_b, uio_out_b, uio_oe_b;
    tt_um_chinmayasharma_pemu u_a (.ui_in(ui_in), .uo_out(uo_a), .uio_in(uio_in),
        .uio_out(uio_out_a), .uio_oe(uio_oe_a), .ena(1'b1), .clk(clk), .rst_n(rst_n));
    tt_um_chinmayasharma_pemu u_b (.ui_in(ui_in), .uo_out(uo_b), .uio_in(uio_in),
        .uio_out(uio_out_b), .uio_oe(uio_oe_b), .ena(1'b1), .clk(clk), .rst_n(rst_n));
    reg [1:0] cyc = 2'd0;
    always @(posedge clk) if (cyc != 2'd3) cyc <= cyc + 2'd1;
    always @(*) if (cyc < 2'd2) assume (!rst_n);
    always @(*) if (cyc >= 2'd1) begin
        assert (uo_a == uo_b);
        assert (uio_out_a == uio_out_b);
        assert (uio_oe_a == uio_oe_b);
    end
    always @(posedge clk) if (cyc >= 2'd1 && $past(!rst_n))
        assert (uio_oe_a == 8'h00 && uio_out_a == 8'h00 && uo_a[6:0] == 7'h00);
endmodule
