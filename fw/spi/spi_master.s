; =====================================================================================
; PEMU SPI master                                       fw/spi/spi_master.s  (47 words)
; =====================================================================================
; Pins     MOSI, SCK, CS = physical output pins (0..14), MISO = any readable pin.
;          default: uio[0] MOSI, uio[1] SCK, uio[2] CS_N, uio[3] MISO.
; Config   SHIFTCFG = PULL_THRESH = PUSH_THRESH = W (word bits 1..16), OUT/IN_LSB_FIRST
;          for LSB-first, no autopull/autopush.   CLKDIV = f_clk / (6|7 * f_sck).
; GPRs     r3 = mode: bit0 = CPHA, bit1 = CPOL      r4 = fill word sent when NOTX
;          r5 = W (bits per word)                   r0 = 0 (constant)
; Host     TX FIFO: a header word, then (unless NOTX) `count` data words:
;            [15] HOLD  keep CS asserted after this command (multi-part transactions)
;            [14] NORX  discard MISO words (write-only, host need not pop)
;            [13] NOTX  do not pull data words, transmit r4 instead (read-only)
;            [12] NOCS  do not assert CS at the start (continue / pure release)
;            [11:0] count of words (0 = CS operation only)
;          e.g. 0x8000 = assert CS and keep it, 0x1000 = release CS.
;          RX FIFO: one right-justified MISO word per transferred word (unless NORX).
; Timing   CPHA0: 6 ticks per bit, SCK duty 50 %   (t = tick of the leading edge)
;            CPHA0: MOSI set at t-2 (1 tick after the previous trailing edge),
;                   MISO sampled at t+2 (= pad value at t+2 ticks - 2 clocks), trail t+3
;            CPHA1: 7 ticks per bit (high 3, low 4): lead t, MOSI set at t+1,
;                   trail t+3, MISO sampled at t+5
;          per-word overhead ~9 ticks (SCK idle), per-command ~10 ticks.
;          CPOL only sets the idle level (both edges are TGL), so all 4 modes share
;          the bit loops.
; Limits   f_sck max = f_clk/6 = 8.33 MHz at 50 MHz (div = 1); MISO must be valid
;          2 clocks (40 ns) after the edge that launches it at that speed.
;          min f_sck = f_clk/(6*65536) = 127 Hz.
; =====================================================================================
        .equ MOSI, 0
        .equ SCK,  1
        .equ CS,   2
        .equ MISO, 3

        .cfg SHIFTCFG 0x0880    ; MSB first, 8-bit words (driver overrides)

init:   SET   CS
        DRV   CS
        CLR   MOSI
        DRV   MOSI
        CLR   SCK
        BTST  r3, 1             ; CPOL
        JZ    pol0
        SET   SCK
pol0:   DRV   SCK
cmd:    MOV   r2, TXF           ; header (blocking)
        BTST  r2, 12            ; NOCS?
        JNZ   cnt
        CLR   CS
cnt:    MOV   r1, r2
        SHLI  r1, 4
        SHRI  r1, 4             ; r1 = count
        JZ    done              ; count == 0: CS operation only
word:   BTST  r2, 13            ; NOTX?
        JZ    fromtx
        MOV   OSR, r4
        JMP   go
fromtx: PULL
go:     MOV   r6, r5            ; bit counter
        BTST  r3, 0             ; CPHA?
        JNZ   ph1
        OUTB  MOSI              ; CPHA0: first bit before the leading edge
b0:     TGL   SCK [1]           ; leading edge
        INB   MISO
        TGL   SCK               ; trailing edge
        OUTB  MOSI              ; next bit (0 after the last one)
        DJNZ  r6, b0
        JMP   wdone
ph1:    TGL   SCK               ; CPHA1: t0 leading edge
        OUTB  MOSI [1]          ; t1 data
        TGL   SCK [1]           ; t3 trailing edge
        INB   MISO              ; t5 sample (pad value at t5 - 2 clocks)
        DJNZ  r6, ph1           ; t6
wdone:  BTST  r2, 14            ; NORX?
        JNZ   norx
        PUSH                    ; blocking: SCK simply pauses if the host is slow
        JMP   nxt
norx:   MOV   ISR, r0
nxt:    DJNZ  r1, word
done:   BTST  r2, 15            ; HOLD?
        JNZ   cmd
        SET   CS
        JMP   cmd
