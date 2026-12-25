// 64x16 via IHP RM_IHPSG13_1P_64x16_c2 macro (blackbox) - for area accounting
`default_nettype none
(* blackbox *)
module RM_IHPSG13_1P_64x16_c2 (input A_CLK, input A_MEN, input A_WEN, input A_REN,
  input [5:0] A_ADDR, input [15:0] A_DIN, input A_DLY, output [15:0] A_DOUT);
endmodule
module mem_sram (input wire clk, input wire we, input wire [5:0] addr, input wire [15:0] wdata, output wire [15:0] rdata);
  RM_IHPSG13_1P_64x16_c2 sram (.A_CLK(clk), .A_MEN(1'b1), .A_WEN(we), .A_REN(~we), .A_ADDR(addr), .A_DIN(wdata), .A_DLY(1'b1), .A_DOUT(rdata));
endmodule
