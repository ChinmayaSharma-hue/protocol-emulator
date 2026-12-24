; =====================================================================================
; PEMU UART receiver                                     fw/uart/uart_rx.s  (22 words)
; =====================================================================================
; Pins     RX = physical input pin (any readable pin; default ui[0] = pin 16).
; Config   SHIFTCFG = IN_LSB_FIRST (no autopush)      CLKDIV = f_clk / (baud * T)
; GPRs     r6 = N = data bits + parity bits (5..10)   (preset by the host)
;          r0 = 0 (constant),  r5 = overrun counter (host reads it via DBG_SEL 5)
; Output   one RX FIFO word per frame:
;              bits [N-1:0] = data bits (LSB first) followed by the parity bit
;              bit  15      = framing error (stop bit sampled low)  -> break = 0 + FE
;          parity is checked by the host driver.
; Timing   T ticks per bit (T = 8..16 -> 8x..16x oversampling).  Let e be the tick in which
;          the level-WAIT sees the start bit (true edge in (e-1, e]).
;            e+H          TSTB  start-bit centre check, H = T/2-1   (glitch -> re-hunt)
;            e+H+T*k      INB   data/parity bit k = 1..N         (centre +-0.5 tick)
;            s=e+H+T(N+1) TSTB  stop bit -> C ; s+2 PUSH nb ; s+4 back in the hunt WAIT
;          Back-to-back frames: the next start edge comes at about s + T/2 + 0.5 ticks,
;          i.e. s+4.5 for T=8 and s+8.5 for T=16, so the hunt is always armed in time.
;          The hunt WAIT is a *level* wait, so a start bit that arrives early (fast peer)
;          is still caught, just sampled slightly late.  Peer baud tolerance (8N1, frames
;          back to back, model sweep): T=16 -4.5..+4.0 %, T=8 (6.25 MBd) -3.5..+2.5 %.
; Errors   framing error: word pushed with bit 15 set, then wait for the line to go
;          high (a break is reported once).  RX FIFO full: the frame is dropped and r5
;          is incremented (the receiver keeps its timing).
; Limits   T >= 8 -> max baud = f_clk/8 = 6.25 MBd at 50 MHz; min f_clk/(16*65536).
; =====================================================================================
        .equ RX, 16             ; physical RX pin
        .equ T,  16             ; ticks per bit (8..16)
        .equ H,  T/2-1          ; start-bit check offset (ticks after the hunt WAIT)

        .cfg SHIFTCFG 0x0002    ; IN_LSB_FIRST

start:  WAIT  RX, HIGH          ; idle (or end of a break) before hunting
hunt:   WAIT  RX, LOW           ; tick e: start bit seen
        DELAY H-2               ; e+1 .. e+H-1
        TSTB  RX                ; e+H: centre of the start bit
        JC    hunt              ; high again -> glitch, re-hunt
        MOV   r1, r6            ; bit counter
        DELAY T-4               ; up to e+H+T-1
bit:    INB   RX [T-2]          ; sample bit centre
        DJNZ  r1, bit
        TSTB  RX                ; s: stop bit -> C
        JNC   ferr
        PUSH  NB                ; s+2: frame -> RX FIFO (C=1 if full)
        JNC   hunt              ; s+3 -> hunt WAIT at s+4
ovr:    MOV   ISR, r0           ; FIFO full: drop the frame
        ADDI  r5, 1
        JMP   start
ferr:   MOV   r2, ISR           ; stop bit low: flag framing error in bit 15
        BSET  r2, 15
        MOV   ISR, r2
        PUSH  NB
        JC    ovr
        JMP   start             ; wait for the line to return high
