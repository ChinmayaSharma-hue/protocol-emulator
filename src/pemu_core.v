/*
 * PEMU bit-engine core.
 * SPDX-License-Identifier: Apache-2.0
 *
 * One single-issue 16-bit CPU specialised for bit-banging (docs/ARCHITECTURE.md).
 * Fetch / decode / execute in one clock: the instruction word comes from an
 * asynchronous IMEM read at `imem_addr` (= PC).  All architectural state only
 * changes on a *tick* (one clock in which the fractional divider fires, or a
 * host single-step).
 *
 * Per-core host configuration registers (CTRL, CLKDIV, PINBASE, SHIFTCFG, CRC,
 * CODEC, DBG) live inside this module.
 */
`default_nettype none

module pemu_core #(
    parameter CORE_ID = 0,
    parameter IMEM_AW = 6            // log2(IMEM_DEPTH), 1..8
) (
    input  wire               clk,
    input  wire               rst_n,
    // ---- host configuration port (register offset 0..15 of this core)
    input  wire               host_we,
    input  wire [3:0]         host_addr,
    input  wire [15:0]        host_wdata,
    output reg  [15:0]        host_rdata,
    input  wire               g_set_en,   // GCTRL set-EN for this core
    input  wire               g_clr_en,   // GCTRL clear-EN for this core
    input  wire               g_soft_rst, // GCTRL soft reset (all cores)
    output wire               en_o,
    // ---- instruction memory
    output wire [IMEM_AW-1:0] imem_addr,
    input  wire [15:0]        ins,
    input  wire               freeze,     // IMEM port borrowed by host this cycle: no tick
    // ---- TX FIFO (host / chain -> core)
    input  wire               txf_empty,
    input  wire [15:0]        txf_head,
    input  wire [2:0]         txf_level,
    output wire               txf_pop,
    input  wire               txf_drop,   // host push dropped (FIFO full): count it
    // ---- RX FIFO (core -> host)
    input  wire               rxf_full,
    input  wire [2:0]         rxf_level,
    output wire               rxf_push,
    output reg  [15:0]        rxf_wdata,
    // ---- chain push into TX FIFO of core (id+1) mod NUM_CORES
    output wire               chain_req,
    output wire [15:0]        chain_data,
    input  wire               chain_ack,
    // ---- pins
    input  wire [31:0]        pin_in,     // synchronised readable pin space
    output reg  [14:0]        pin_out,    // shadow out bits (physical pins 0..14)
    output reg  [14:0]        pin_oe,     // shadow oe bits
    // ---- events
    input  wire [7:0]         events,
    output wire [7:0]         ev_set,
    output wire [7:0]         ev_clr,
    output wire               evc_req,    // EVWAITC wants to consume events[evc_idx]
    output wire [2:0]         evc_idx,
    input  wire               evc_grant,
    input  wire [15:0]        timestamp
);
  localparam AW = IMEM_AW;

  // ------------------------------------------------------------------ config
  reg        en;
  reg [7:0]  start_pc;
  reg [15:0] div_int;
  reg [7:0]  div_frac;
  reg [4:0]  pinbase;
  reg [13:0] shcfg;
  reg [31:0] poly;
  reg [6:0]  crccfg;
  reg [7:0]  codec;
  reg [3:0]  dbg_sel;
  reg [7:0]  drops;

  // ------------------------------------------------------------------ state
  reg [AW-1:0] pc;
  reg [127:0]  rfv;           // r0..r7, r_i = rfv[16*i +: 16]
  reg          fz, fc, fs, fe;
  reg [7:0]    lr;
  reg [15:0]   osr;
  reg [4:0]    ocnt;
  reg [15:0]   isr;
  reg [4:0]    icnt;
  reg [31:0]   crc;
  reg [3:0]    run;
  reg          last;
  reg          ntx, nrx;
  reg [15:0]   dly;
  reg          waiting, prev;
  reg [15:0]   outmask;
  reg [15:0]   div_cnt;
  reg [7:0]    div_acc;
  reg          step_pend;

  // ------------------------------------------------------------------ config decode
  wire       out_lsb    = shcfg[0];
  wire       in_lsb     = shcfg[1];
  wire       autopull   = shcfg[2];
  wire       autopush   = shcfg[3];
  wire [4:0] pull_th    = (shcfg[7:4]  == 4'd0) ? 5'd16 : {1'b0, shcfg[7:4]};
  wire [4:0] push_th    = (shcfg[11:8] == 4'd0) ? 5'd16 : {1'b0, shcfg[11:8]};
  wire       opendrain  = shcfg[12];
  wire       crc_auto   = shcfg[13];
  wire       nrzi_tx_en = codec[0];
  wire       nrzi_rx_en = codec[1];
  wire       stuff_tx   = codec[2];
  wire       stuff_rx   = codec[3];
  wire       stuff_mode = codec[4];
  wire [3:0] stuff_n    = {1'b0, codec[7:5]} + 4'd1;
  wire [31:0] crc_mask  = ~(32'hFFFF_FFFE << crccfg[4:0]);

  // ------------------------------------------------------------------ PC helpers
  wire [AW-1:0] pc_inc = pc + 1'b1;
  wire [AW-1:0] tgt    = ins[AW-1:0];
  wire [7:0]    pc8, pc_inc8;
  generate
    if (AW < 8) begin : g_pcext
      assign pc8     = {{(8-AW){1'b0}}, pc};
      assign pc_inc8 = {{(8-AW){1'b0}}, pc_inc};
    end else begin : g_pcfull
      assign pc8     = pc;
      assign pc_inc8 = pc_inc;
    end
  endgenerate
  assign imem_addr = pc;
  assign en_o      = en;

  // ------------------------------------------------------------------ tick
  wire [15:0] div_eff  = (div_int == 16'd0) ? 16'd1 : div_int;
  wire        div_fire = (div_cnt == 16'd0);
  wire [8:0]  acc_sum  = {1'b0, div_acc} + {1'b0, div_frac};
  // host register write decode (needed by `tick`: a RESTART / soft-reset cycle is not a tick)
  wire hw_ctrl    = host_we & (host_addr == 4'h0);
  wire restart    = (hw_ctrl & host_wdata[1]) | g_soft_rst;
  wire        tick     = ~freeze & ~restart & (en ? div_fire : step_pend);
  wire        exec     = tick & (dly == 16'd0);
  reg         stall;
  wire        done     = exec & ~stall;

  // ------------------------------------------------------------------ decode
  wire [3:0] op      = ins[15:12];
  wire [3:0] sub     = ins[11:8];
  wire [3:0] d4      = ins[3:0];
  wire [4:0] spr     = ins[7:3];
  wire [3:0] imm4    = ins[5:2];
  wire [2:0] pinop   = ins[11:9];
  wire [2:0] evn     = ins[6:4];
  wire       is_alu  = (op == 4'h3);
  wire       is_movs = (op == 4'hB);
  wire       is_wait = (op == 4'h7);
  wire       is_inb  = (pinop == 3'd6);

  wire [2:0]  ra = is_movs ? ins[10:8] : (is_wait ? 3'd7 : ins[11:9]);
  wire [2:0]  rb = ins[8:6];
  wire [15:0] va = rfv[{ra, 4'b0000} +: 16];
  wire [15:0] vb = rfv[{rb, 4'b0000} +: 16];

  // ------------------------------------------------------------------ pins
  wire [4:0]  prel    = is_wait ? ins[9:5] : ins[8:4];
  wire [4:0]  pidx    = pinbase + prel;
  wire        pin_val = pin_in[pidx];
  wire        pidx_ok = (pidx < 5'd15);
  wire [3:0]  pi      = pidx[3:0];

  wire [31:0] oe32    = {17'b0, pin_oe};
  wire [31:0] win_src = (spr == 5'd1) ? oe32 : pin_in;
  // rotators: only slices of the 64-bit intermediates are used
  /* verilator lint_off UNUSEDSIGNAL */
  wire [63:0] win_dbl = {win_src, win_src} >> pinbase;     // rotate right
  wire [15:0] win_rd  = win_dbl[15:0];
  wire [63:0] wv_dbl  = {16'b0, va, 16'b0, va} << pinbase; // rotate left
  wire [63:0] wm_dbl  = {16'b0, outmask, 16'b0, outmask} << pinbase;
  /* verilator lint_on UNUSEDSIGNAL */
  wire [14:0] wv15    = wv_dbl[46:32];
  wire [14:0] wm15    = wm_dbl[46:32];

  // ------------------------------------------------------------------ adder (shared)
  reg  [15:0] add_b;
  reg         add_cin;
  wire [16:0] add_sum = {1'b0, va} + {1'b0, add_b} + {16'b0, add_cin};
  wire        add_z   = (add_sum[15:0] == 16'd0);
  always @(*) begin
    add_b   = 16'hFFFF;               // default: va - 1 (DJNZ, WAIT timeout)
    add_cin = 1'b0;
    case (op)
      4'h2: begin add_b = {{7{ins[8]}}, ins[8:0]}; add_cin = 1'b0; end      // ADDI
      4'hC: begin add_b = ~{7'b0, ins[8:0]};       add_cin = 1'b1; end      // CMPI
      4'h3: begin
        case (ins[5:2])
          4'd1:    begin add_b = vb;  add_cin = 1'b0; end                     // ADD
          4'd13:   begin add_b = vb;  add_cin = fc;   end                     // ADC
          4'd14:   begin add_b = ~vb; add_cin = ~fc;  end                     // SBC
          default: begin add_b = ~vb; add_cin = 1'b1; end                     // SUB/CMP
        endcase
      end
      default: ;
    endcase
  end

  // ------------------------------------------------------------------ shifter (shared)
  wire [15:0] sh_src = is_alu ? vb : va;
  wire [3:0]  sh_n   = is_alu ? 4'd1 : imm4;
  wire [31:0] shl_t  = {16'b0, sh_src} << sh_n;
  wire [31:0] shr_t  = {sh_src, 16'b0} >> sh_n;
  wire [15:0] rol_r  = shl_t[15:0] | shl_t[31:16];
  wire [15:0] ror_r  = shr_t[31:16] | shr_t[15:0];
  reg  [15:0] brev_r;
  integer bi;
  always @(*) begin
    for (bi = 0; bi < 16; bi = bi + 1) brev_r[bi] = vb[15-bi];
  end
  wire [15:0] bitmask = 16'h0001 << imm4;

  // ------------------------------------------------------------------ shift path
  wire [3:0]  pull_sh  = 4'd0 - shcfg[7:4];
  wire [15:0] osr_src  = is_movs ? va : txf_head;
  wire [15:0] osr_ld   = out_lsb ? osr_src : (osr_src << pull_sh);

  wire        stuff_tx_now = stuff_tx & (run == stuff_n);
  wire        need_pull    = ~stuff_tx_now & (ocnt == 5'd0) & autopull;
  wire [15:0] osr_e    = need_pull ? osr_ld : osr;
  wire [4:0]  ocnt_e   = need_pull ? pull_th : ocnt;
  wire        obit     = (ocnt_e != 5'd0) & (out_lsb ? osr_e[0] : osr_e[15]);
  wire [15:0] osr_sh   = out_lsb ? {1'b0, osr_e[15:1]} : {osr_e[14:0], 1'b0};
  wire [4:0]  ocnt_dec = (ocnt_e != 5'd0) ? (ocnt_e - 5'd1) : 5'd0;

  wire        inb_dec     = nrzi_rx_en ? (pin_val == nrx) : pin_val;
  wire        destuff_now = stuff_rx & (run == stuff_n);
  wire [4:0]  icnt_inc    = icnt[4] ? icnt : (icnt + 5'd1);
  reg  [15:0] isr_ins;
  always @(*) begin
    if (in_lsb) begin
      isr_ins = isr;
      if (!icnt[4]) isr_ins[icnt[3:0]] = inb_dec;
    end else begin
      isr_ins = {isr[14:0], inb_dec};
    end
  end

  // stuffing run counter update for a data bit
  wire        run_bit = is_inb ? inb_dec : obit;
  wire [3:0]  run_upd = stuff_mode ? ((run_bit == last) ? (run + 4'd1) : 4'd1)
                                   : (run_bit ? (run + 4'd1) : 4'd0);
  wire        stuff_bit = stuff_mode ? ~last : 1'b0;

  // CRC (one feed per tick)
  wire        crc_bit = (op == 4'hA) ? fc : run_bit;
  wire        crc_fb  = (crccfg[5] ? crc[0] : crc[crccfg[4:0]]) ^ crc_bit;
  wire [31:0] crc_shf = crccfg[5] ? {1'b0, crc[31:1]} : {crc[30:0], 1'b0};
  wire [31:0] crc_fed = (crc_shf ^ (crc_fb ? poly : 32'h0)) & crc_mask;

  // ------------------------------------------------------------------ execute
  reg [AW-1:0] pc_n;
  reg          z_n, c_n, s_n, e_n;
  reg [7:0]    lr_n;
  reg [15:0]   osr_n, isr_n;
  reg [4:0]    ocnt_n, icnt_n;
  reg [31:0]   crc_n;
  reg [3:0]    run_n;
  reg          last_n, ntx_n, nrx_n;
  reg [15:0]   outmask_n;
  reg [4:0]    pinbase_n;
  reg [14:0]   out_n, oe_n;
  reg          rf_we;
  reg [15:0]   rf_wd;
  reg [15:0]   dly_n;
  reg          prev_n;
  reg          halt;
  reg          pop_r, push_r, chain_r, evc_r;
  reg [7:0]    evset_r, evclr_r;
  reg          lbit, line, pin_ok, prev_eff, cond, jt;
  reg [15:0]   res;

  always @(*) begin
    stall     = 1'b0;
    pc_n      = pc_inc;
    z_n = fz; c_n = fc; s_n = fs; e_n = fe;
    lr_n      = lr;
    osr_n     = osr;   ocnt_n = ocnt;
    isr_n     = isr;   icnt_n = icnt;
    crc_n     = crc;
    run_n     = run;   last_n = last;
    ntx_n     = ntx;   nrx_n  = nrx;
    outmask_n = outmask;
    pinbase_n = pinbase;
    out_n     = pin_out;
    oe_n      = pin_oe;
    rf_we     = 1'b0;
    rf_wd     = 16'h0000;
    dly_n     = 16'h0000;
    prev_n    = 1'b0;
    halt      = 1'b0;
    pop_r     = 1'b0;
    push_r    = 1'b0;
    chain_r   = 1'b0;
    evc_r     = 1'b0;
    evset_r   = 8'h00;
    evclr_r   = 8'h00;
    rxf_wdata = isr;
    lbit = 1'b0; line = 1'b0; pin_ok = 1'b0; prev_eff = 1'b0; cond = 1'b0; jt = 1'b0;
    res  = 16'h0000;

    case (op)
      // -------------------------------------------------- SYS
      4'h0: begin
        dly_n = {12'b0, d4};
        case (sub)
          4'd1: halt = 1'b1;
          4'd2: pc_n = lr[AW-1:0];
          4'd3: begin                                   // PULL
            if (txf_empty) begin
              if (ins[7]) stall = 1'b1; else c_n = 1'b1;
            end else begin
              pop_r  = 1'b1;
              osr_n  = osr_ld;
              ocnt_n = pull_th;
              if (!ins[7]) c_n = 1'b0;
            end
          end
          4'd4: begin                                   // PUSH
            if (rxf_full) begin
              if (ins[7]) stall = 1'b1; else c_n = 1'b1;
            end else begin
              push_r = 1'b1;
              isr_n  = 16'h0000;
              icnt_n = 5'd0;
              if (!ins[7]) c_n = 1'b0;
            end
          end
          4'd5: evset_r[evn] = 1'b1;                    // EVSET
          4'd6: evclr_r[evn] = 1'b1;                    // EVCLR
          4'd7: if (events[evn] != ins[7]) stall = 1'b1; // EVWAIT
          4'd8: begin                                   // EVWAITC
            evc_r = events[evn];
            if (events[evn] & evc_grant) evclr_r[evn] = 1'b1;
            else stall = 1'b1;
          end
          default: ;
        endcase
      end
      // -------------------------------------------------- LDI
      4'h1: begin rf_we = 1'b1; rf_wd = {7'b0, ins[8:0]}; end
      // -------------------------------------------------- ADDI
      4'h2: begin rf_we = 1'b1; rf_wd = add_sum[15:0]; z_n = add_z; c_n = add_sum[16]; end
      // -------------------------------------------------- ALU
      4'h3: begin
        rf_we = 1'b1;
        case (ins[5:2])
          4'd0:  res = vb;
          4'd1:  begin res = add_sum[15:0]; c_n = add_sum[16];  end
          4'd2:  begin res = add_sum[15:0]; c_n = ~add_sum[16]; end
          4'd3:  res = va & vb;
          4'd4:  res = va | vb;
          4'd5:  res = va ^ vb;
          4'd6:  res = ~vb;
          4'd7:  begin res = shl_t[15:0];  c_n = shl_t[16]; end
          4'd8:  begin res = shr_t[31:16]; c_n = shr_t[15]; end
          4'd9:  begin rf_we = 1'b0; res = add_sum[15:0]; c_n = ~add_sum[16]; end
          4'd10: begin rf_we = 1'b0; res = va & vb; end
          4'd11: res = {vb[7:0], vb[15:8]};
          4'd12: res = brev_r;
          4'd13: begin res = add_sum[15:0]; c_n = add_sum[16];  end
          4'd14: begin res = add_sum[15:0]; c_n = ~add_sum[16]; end
          default: rf_we = 1'b0;
        endcase
        rf_wd = res;
        if (ins[5:2] != 4'd15) z_n = (res == 16'h0000);
      end
      // -------------------------------------------------- JMP
      4'h4: begin
        case (sub)
          4'd0:  jt = 1'b1;
          4'd1:  jt = fz;
          4'd2:  jt = ~fz;
          4'd3:  jt = fc;
          4'd4:  jt = ~fc;
          4'd5:  jt = ~txf_empty;
          4'd6:  jt = ~rxf_full;
          4'd7:  jt = (ocnt == 5'd0);
          4'd8:  jt = (icnt == 5'd0);
          4'd9:  begin jt = fs; s_n = 1'b0; end
          4'd10: begin jt = fe; e_n = 1'b0; end
          default: jt = 1'b0;
        endcase
        if (jt) pc_n = tgt;
      end
      // -------------------------------------------------- DJNZ / CALL
      4'h5: begin
        if (ins[8]) begin
          lr_n = pc_inc8;
          pc_n = tgt;
        end else begin
          rf_we = 1'b1;
          rf_wd = add_sum[15:0];
          if (!add_z) pc_n = tgt;
        end
      end
      // -------------------------------------------------- PIN
      4'h6: begin
        dly_n = {12'b0, d4};
        case (pinop)
          3'd0: if (pidx_ok) out_n[pi] = 1'b0;
          3'd1: if (pidx_ok) out_n[pi] = 1'b1;
          3'd2: if (pidx_ok) out_n[pi] = ~pin_out[pi];
          3'd3: if (pidx_ok) oe_n[pi]  = 1'b0;
          3'd4: if (pidx_ok) oe_n[pi]  = 1'b1;
          3'd5: begin                                   // OUTB
            if (stuff_tx_now) begin
              lbit   = stuff_bit;
              s_n    = 1'b1;
              run_n  = stuff_mode ? 4'd1 : 4'd0;
              last_n = stuff_bit;
            end else begin
              if (need_pull & txf_empty) stall = 1'b1;
              pop_r  = need_pull;
              osr_n  = osr_sh;
              ocnt_n = ocnt_dec;
              lbit   = obit;
              if (stuff_tx) begin run_n = run_upd; last_n = obit; end
              if (crc_auto) crc_n = crc_fed;
            end
            line = nrzi_tx_en ? (lbit ? ntx : ~ntx) : lbit;
            if (nrzi_tx_en) ntx_n = line;
            if (pidx_ok) begin
              if (opendrain) begin out_n[pi] = 1'b0; oe_n[pi] = ~line; end
              else out_n[pi] = line;
            end
          end
          3'd6: begin                                   // INB
            if (nrzi_rx_en) nrx_n = pin_val;
            if (destuff_now) begin
              s_n = 1'b1;
              if (inb_dec != stuff_bit) e_n = 1'b1;
              run_n  = stuff_mode ? 4'd1 : 4'd0;
              last_n = inb_dec;
            end else begin
              isr_n  = isr_ins;
              icnt_n = icnt_inc;
              if (stuff_rx) begin run_n = run_upd; last_n = inb_dec; end
              if (crc_auto) crc_n = crc_fed;
              if (autopush && (icnt_inc == push_th)) begin
                if (rxf_full) stall = 1'b1;
                push_r    = 1'b1;
                rxf_wdata = isr_ins;
                isr_n     = 16'h0000;
                icnt_n    = 5'd0;
              end
            end
          end
          default: begin c_n = pin_val; z_n = ~pin_val; end // TSTB
        endcase
      end
      // -------------------------------------------------- WAIT
      4'h7: begin
        dly_n    = {12'b0, d4};
        pin_ok   = (pin_val == ins[10]);
        prev_eff = waiting & prev;
        cond     = ins[11] ? (prev_eff & pin_ok) : pin_ok;
        prev_n   = prev_eff | ~pin_ok;
        if (cond) c_n = 1'b0;
        else if (ins[4]) begin
          rf_we = 1'b1;               // r7 <- r7 - 1 (ra = 7)
          rf_wd = add_sum[15:0];
          if (add_z) c_n = 1'b1; else stall = 1'b1;
        end else stall = 1'b1;
      end
      // -------------------------------------------------- DELAY / DELAYR
      4'h8: dly_n = {4'b0, ins[11:0]};
      4'h9: if (!ins[8]) dly_n = va;
      // -------------------------------------------------- CRC / codec
      4'hA: begin
        case (sub)
          4'd0: crc_n = crccfg[6] ? crc_mask : 32'h0;
          4'd1: crc_n = crc_fed;
          4'd2: begin run_n = 4'd0; last_n = 1'b1; ntx_n = 1'b1; nrx_n = 1'b1; end
          default: ;
        endcase
      end
      // -------------------------------------------------- MOVS
      4'hB: begin
        if (!ins[11]) begin                              // MOV rd, spr
          rf_we = 1'b1;
          case (spr)
            5'd0, 5'd1: rf_wd = win_rd;
            5'd2:  rf_wd = outmask;
            5'd3:  rf_wd = osr;
            5'd4:  rf_wd = isr;
            5'd5:  begin
              if (txf_empty) begin stall = 1'b1; rf_we = 1'b0; end
              else begin pop_r = 1'b1; rf_wd = txf_head; end
            end
            5'd7:  rf_wd = crc[15:0];
            5'd8:  rf_wd = crc[31:16];
            5'd9:  rf_wd = timestamp;
            5'd10: rf_wd = {8'b0, events};
            5'd11: rf_wd = {11'b0, pinbase};
            5'd12: rf_wd = {12'b0, fe, fs, fc, fz};
            5'd13: rf_wd = CORE_ID;
            5'd14: rf_wd = {3'b0, ocnt, 3'b0, icnt};
            5'd15: rf_wd = {8'b0, lr};
            default: rf_wd = 16'h0000;
          endcase
        end else begin                                   // MOV spr, rs
          case (spr)
            5'd0:  out_n     = (pin_out & ~wm15) | (wv15 & wm15);
            5'd1:  oe_n      = (pin_oe  & ~wm15) | (wv15 & wm15);
            5'd2:  outmask_n = va;
            5'd3:  begin osr_n = osr_ld; ocnt_n = pull_th; end
            5'd4:  begin isr_n = va; icnt_n = 5'd0; end
            5'd6:  begin
              rxf_wdata = va;
              if (rxf_full) stall = 1'b1; else push_r = 1'b1;
            end
            5'd7:  crc_n[15:0]  = va;
            5'd8:  crc_n[31:16] = va;
            5'd10: begin evset_r = va[7:0]; evclr_r = ~va[7:0]; end
            5'd11: pinbase_n = va[4:0];
            5'd12: begin z_n = va[0]; c_n = va[1]; s_n = va[2]; e_n = va[3]; end
            5'd15: lr_n = va[7:0];
            5'd16: begin chain_r = 1'b1; if (!chain_ack) stall = 1'b1; end
            default: ;
          endcase
        end
      end
      // -------------------------------------------------- CMPI
      4'hC: begin z_n = add_z; c_n = ~add_sum[16]; end
      // -------------------------------------------------- bit / shift immediate
      4'hD: begin
        case (ins[8:6])
          3'd0: z_n = ~|(va & bitmask);
          3'd1: begin rf_we = 1'b1; res = va | bitmask;  z_n = (res == 16'h0); end
          3'd2: begin rf_we = 1'b1; res = va & ~bitmask; z_n = (res == 16'h0); end
          3'd3: begin rf_we = 1'b1; res = va ^ bitmask;  z_n = (res == 16'h0); end
          3'd4: begin res = shl_t[15:0];  if (imm4 != 4'd0) begin rf_we = 1'b1; c_n = shl_t[16]; end z_n = (res == 16'h0); end
          3'd5: begin res = shr_t[31:16]; if (imm4 != 4'd0) begin rf_we = 1'b1; c_n = shr_t[15]; end z_n = (res == 16'h0); end
          3'd6: begin res = rol_r;        if (imm4 != 4'd0) begin rf_we = 1'b1; c_n = rol_r[0];  end z_n = (res == 16'h0); end
          default: begin res = ror_r;     if (imm4 != 4'd0) begin rf_we = 1'b1; c_n = ror_r[15]; end z_n = (res == 16'h0); end
        endcase
        rf_wd = res;
      end
      default: ;                                         // 0xE, 0xF: NOP
    endcase
  end

  assign txf_pop    = done & pop_r;
  assign rxf_push   = done & push_r;
  assign chain_req  = exec & chain_r;
  assign chain_data = va;
  assign ev_set     = done ? evset_r : 8'h00;
  assign ev_clr     = done ? evclr_r : 8'h00;
  assign evc_req    = exec & evc_r;
  assign evc_idx    = evn;

  // ------------------------------------------------------------------ host register write decode
  /* verilator lint_off UNUSEDSIGNAL */  // START_PC bits above the IMEM depth are ignored
  wire [7:0] rst_pc = hw_ctrl ? host_wdata[15:8] : start_pc;
  /* verilator lint_on UNUSEDSIGNAL */
  wire hw_pinbase = host_we & (host_addr == 4'h4);
  wire hw_dbg     = host_we & (host_addr == 4'hB) & ~dbg_sel[3];

  // ------------------------------------------------------------------ config registers
  always @(posedge clk) begin
    if (!rst_n) begin
      en        <= 1'b0;
      start_pc  <= 8'h00;
      div_int   <= 16'h0000;
      div_frac  <= 8'h00;
      shcfg     <= 14'h0000;
      poly      <= 32'h0;
      crccfg    <= 7'h00;
      codec     <= 8'h00;
      dbg_sel   <= 4'h0;
      drops     <= 8'h00;
      step_pend <= 1'b0;
    end else begin
      if (done & halt) en <= 1'b0;
      // GCTRL (v1.2): soft reset first, then set bits, then clear bits (clear wins)
      if (g_soft_rst) en <= 1'b0;
      if (g_set_en)   en <= 1'b1;
      if (g_clr_en)   en <= 1'b0;
      if (~freeze) step_pend <= 1'b0;
      if (txf_drop && drops != 8'hFF) drops <= drops + 8'd1;
      if (g_soft_rst) drops <= 8'h00;
      if (host_we) begin
        case (host_addr)
          4'h0: begin
            en        <= host_wdata[0];
            start_pc  <= host_wdata[15:8];
            step_pend <= host_wdata[2] & ~host_wdata[0];
          end
          4'h2: div_int  <= host_wdata;
          4'h3: div_frac <= host_wdata[7:0];
          4'h5: shcfg    <= host_wdata[13:0];
          4'h6: poly[15:0]  <= host_wdata;
          4'h7: poly[31:16] <= host_wdata;
          4'h8: crccfg   <= host_wdata[6:0];
          4'h9: codec    <= host_wdata[7:0];
          4'hA: dbg_sel  <= host_wdata[3:0];
          4'hC: drops    <= 8'h00;
          default: ;
        endcase
      end
    end
  end

  // ------------------------------------------------------------------ divider
  always @(posedge clk) begin
    if (!rst_n || restart) begin
      div_cnt <= 16'h0000;
      div_acc <= 8'h00;
    end else if (en & ~freeze) begin
      if (div_fire) begin
        div_acc <= acc_sum[7:0];
        div_cnt <= div_eff - 16'd1 + {15'b0, acc_sum[8]};
      end else begin
        div_cnt <= div_cnt - 16'd1;
      end
    end
  end

  // ------------------------------------------------------------------ GPRs
  integer ri;
  always @(posedge clk) begin
    if (!rst_n) begin
      rfv <= 128'h0;
    end else begin
      for (ri = 0; ri < 8; ri = ri + 1) begin
        if (hw_dbg && dbg_sel[2:0] == ri[2:0])
          rfv[16*ri +: 16] <= host_wdata;
        else if (exec && rf_we && ra == ri[2:0])
          rfv[16*ri +: 16] <= rf_wd;
      end
    end
  end

  // ------------------------------------------------------------------ PINBASE (host and core writable)
  always @(posedge clk) begin
    if (!rst_n)          pinbase <= 5'd0;
    else if (hw_pinbase) pinbase <= host_wdata[4:0];
    else if (done)       pinbase <= pinbase_n;
  end

  // ------------------------------------------------------------------ architectural state
  always @(posedge clk) begin
    if (!rst_n) begin
      pc      <= {AW{1'b0}};
      fz <= 1'b0; fc <= 1'b0; fs <= 1'b0; fe <= 1'b0;
      lr      <= 8'h00;
      osr     <= 16'h0;  ocnt <= 5'd0;
      isr     <= 16'h0;  icnt <= 5'd0;
      crc     <= 32'h0;
      run     <= 4'd0;   last <= 1'b1;
      ntx     <= 1'b1;   nrx  <= 1'b1;
      dly     <= 16'h0;
      waiting <= 1'b0;   prev <= 1'b0;
      outmask <= 16'hFFFF;
      pin_out <= 15'h0;
      pin_oe  <= 15'h0;
    end else if (restart) begin
      pc      <= rst_pc[AW-1:0];
      fz <= 1'b0; fc <= 1'b0; fs <= 1'b0; fe <= 1'b0;
      osr     <= 16'h0;  ocnt <= 5'd0;
      isr     <= 16'h0;  icnt <= 5'd0;
      run     <= 4'd0;   last <= 1'b1;
      ntx     <= 1'b1;   nrx  <= 1'b1;
      dly     <= 16'h0;
      waiting <= 1'b0;   prev <= 1'b0;
    end else if (tick) begin
      if (dly != 16'h0) begin
        dly <= dly - 16'd1;
      end else begin
        prev    <= prev_n;
        waiting <= stall;
        if (!stall) begin
          pc      <= pc_n;
          fz <= z_n; fc <= c_n; fs <= s_n; fe <= e_n;
          lr      <= lr_n;
          osr     <= osr_n;  ocnt <= ocnt_n;
          isr     <= isr_n;  icnt <= icnt_n;
          crc     <= crc_n;
          run     <= run_n;  last <= last_n;
          ntx     <= ntx_n;  nrx  <= nrx_n;
          outmask <= outmask_n;
          pin_out <= out_n;
          pin_oe  <= oe_n;
          dly     <= dly_n;
        end
      end
    end
  end

  // ------------------------------------------------------------------ host read mux
  reg [15:0] dbg_data;
  always @(*) begin
    case (dbg_sel)
      4'd0, 4'd1, 4'd2, 4'd3, 4'd4, 4'd5, 4'd6, 4'd7:
             dbg_data = rfv[{dbg_sel[2:0], 4'b0000} +: 16];
      4'd8:  dbg_data = osr;
      4'd9:  dbg_data = isr;
      4'd10: dbg_data = crc[15:0];
      4'd11: dbg_data = crc[31:16];
      4'd12: dbg_data = {8'b0, lr};
      4'd13: dbg_data = {3'b0, ocnt, 3'b0, icnt};
      4'd14: dbg_data = {9'b0, rxf_level, 1'b0, txf_level};
      default: dbg_data = 16'h0000;
    endcase
  end

  always @(*) begin
    case (host_addr)
      4'h0: host_rdata = {start_pc, 7'b0, en};
      4'h1: host_rdata = {2'b00, waiting, ~en, fe, fs, fc, fz, pc8};
      4'h2: host_rdata = div_int;
      4'h3: host_rdata = {8'b0, div_frac};
      4'h4: host_rdata = {11'b0, pinbase};
      4'h5: host_rdata = {2'b0, shcfg};
      4'h6: host_rdata = poly[15:0];
      4'h7: host_rdata = poly[31:16];
      4'h8: host_rdata = {9'b0, crccfg};
      4'h9: host_rdata = {8'b0, codec};
      4'hA: host_rdata = {12'b0, dbg_sel};
      4'hB: host_rdata = dbg_data;
      4'hC: host_rdata = {8'b0, drops};
      default: host_rdata = 16'h0000;
    endcase
  end

endmodule
