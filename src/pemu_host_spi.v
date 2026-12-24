/*
 * PEMU host interface: SPI mode-0 slave, oversampled in the clk domain,
 * plus the command state machine (docs/ARCHITECTURE.md section 5).
 * SPDX-License-Identifier: Apache-2.0
 *
 * Inputs cs_n/sck/mosi must already be synchronised.  SCK <= clk/8.
 * MOSI is sampled on the (synchronised) rising SCK edge; MISO is updated on
 * the falling edge.  Each response byte is prepared when the previous byte
 * completes.
 *
 * Byte index b counts bytes in the frame (b = 0 is the command):
 *  0x01 W  : b1 addr, b2 dH, b3 dL -> write
 *  0x02 R  : b1 addr, b2 dummy (data latched at its end), MISO b3 dH, b4 dL
 *  0x03 IW : b1 core, b2 addr, odd b>=3 wH, even b>=4 wL -> write, addr++
 *  0x04 IR : b1 core, b2 addr, odd b>=3 end: read word, addr++; MISO even b>=4 wH, odd b>=5 wL
 *  0x05 TX : b1 core, even b>=2 wH, odd b>=3 wL -> push (dropped if full)
 *  0x06 RX : b1 core, even b>=2 end: peek head; odd b>=3 end: pop if it was valid;
 *            MISO odd b>=3 wH, even b>=4 wL  (a word is popped once its high byte is sent)
 *  0x07 ST : MISO status byte in every byte after the command
 */
`default_nettype none

module pemu_host_spi (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        cs_n,
    input  wire        sck,
    input  wire        mosi,
    output wire        miso,
    // config registers
    output reg         reg_we,
    output reg  [7:0]  reg_addr,
    output wire [15:0] reg_wdata,
    input  wire [15:0] reg_rdata,
    // IMEM
    output reg  [1:0]  core,
    output reg  [7:0]  imem_addr,
    output reg         imem_we,
    output wire [15:0] imem_wdata,
    output reg         imem_re,      // one-cycle read strobe (steals the core's port)
    input  wire [15:0] imem_rdata,
    // FIFOs
    output reg         txf_push,
    output wire [15:0] txf_wdata,
    output reg         rxf_pop,
    input  wire        rxf_empty,
    input  wire [15:0] rxf_head,
    input  wire [7:0]  status
);
  reg       sck_d;
  reg [2:0] bitcnt;
  reg [6:0] rx_sr;
  reg [2:0] bidx;      // byte index, saturating at 7
  reg       par;       // byte index parity
  reg [7:0] cmd;
  reg [7:0] hi;        // first byte of a pair (host->chip)
  reg [7:0] lo;        // pending low byte (chip->host)
  reg [7:0] txb;       // next MISO byte
  reg [7:0] miso_sr;
  reg       rx_valid;  // peeked RX word valid

  wire sck_rise = sck & ~sck_d;
  wire sck_fall = ~sck & sck_d;
  wire [7:0] byte_in = {rx_sr, mosi};
  wire byte_done = ~cs_n & sck_rise & (bitcnt == 3'd7);
  wire odd  = par;            // parity of the byte just completed
  wire ge2  = (bidx >= 3'd2);
  wire ge3  = (bidx >= 3'd3);

  assign miso       = miso_sr[7];
  assign reg_wdata  = {hi, byte_in};
  assign imem_wdata = {hi, byte_in};
  assign txf_wdata  = {hi, byte_in};

  always @(*) begin
    reg_we   = 1'b0;
    imem_we  = 1'b0;
    imem_re  = 1'b0;
    txf_push = 1'b0;
    rxf_pop  = 1'b0;
    if (byte_done) begin
      case (cmd)
        8'h01: reg_we   = (bidx == 3'd3);
        8'h03: imem_we  = ge3 & ~odd & (bidx != 3'd3);
        8'h04: imem_re  = ge3 & odd;
        8'h05: txf_push = ge3 & odd;
        8'h06: rxf_pop  = ge3 & odd & rx_valid;
        default: ;
      endcase
    end
  end

  always @(posedge clk) begin
    if (!rst_n) begin
      sck_d <= 1'b0;
    end else begin
      sck_d <= sck;
    end
  end

  always @(posedge clk) begin
    if (!rst_n || cs_n) begin
      bitcnt   <= 3'd0;
      rx_sr    <= 7'h00;
      bidx     <= 3'd0;
      par      <= 1'b0;
      cmd      <= 8'h00;
      hi       <= 8'h00;
      lo       <= 8'h00;
      txb      <= 8'h00;
      miso_sr  <= 8'h00;
      rx_valid <= 1'b0;
      if (!rst_n) begin
        reg_addr  <= 8'h00;
        imem_addr <= 8'h00;
        core      <= 2'd0;
      end
    end else begin
      if (sck_rise) begin
        bitcnt <= bitcnt + 3'd1;
        rx_sr  <= byte_in[6:0];
      end
      if (sck_fall) begin
        if (bitcnt == 3'd0) miso_sr <= txb;
        else                miso_sr <= {miso_sr[6:0], 1'b0};
      end
      if (byte_done) begin
        if (bidx != 3'd7) bidx <= bidx + 3'd1;
        par <= ~par;
        txb <= 8'h00;
        if (bidx == 3'd0) begin
          cmd <= byte_in;
          if (byte_in == 8'h07) txb <= status;
        end else begin
          case (cmd)
            8'h01: begin
              if (bidx == 3'd1) reg_addr <= byte_in;
              if (bidx == 3'd2) hi <= byte_in;
            end
            8'h02: begin
              if (bidx == 3'd1) reg_addr <= byte_in;
              if (bidx == 3'd2) begin txb <= reg_rdata[15:8]; lo <= reg_rdata[7:0]; end
              if (bidx == 3'd3) txb <= lo;
            end
            8'h03: begin
              if (bidx == 3'd1) core <= byte_in[1:0];
              if (bidx == 3'd2) imem_addr <= byte_in;
              if (ge3 & odd) hi <= byte_in;
              if (ge3 & ~odd & (bidx != 3'd3)) imem_addr <= imem_addr + 8'd1;
            end
            8'h04: begin
              if (bidx == 3'd1) core <= byte_in[1:0];
              if (bidx == 3'd2) imem_addr <= byte_in;
              if (ge3 & odd) begin
                txb <= imem_rdata[15:8];
                lo  <= imem_rdata[7:0];
                imem_addr <= imem_addr + 8'd1;
              end
              if (ge3 & ~odd) txb <= lo;
            end
            8'h05: begin
              if (bidx == 3'd1) core <= byte_in[1:0];
              if (ge2 & ~odd) hi <= byte_in;
            end
            8'h06: begin
              if (bidx == 3'd1) core <= byte_in[1:0];
              if (ge2 & ~odd) begin
                rx_valid <= ~rxf_empty;
                txb <= rxf_empty ? 8'h00 : rxf_head[15:8];
                lo  <= rxf_empty ? 8'h00 : rxf_head[7:0];
              end
              if (ge3 & odd) txb <= lo;
            end
            8'h07: txb <= status;
            default: ;
          endcase
        end
      end
    end
  end

endmodule
