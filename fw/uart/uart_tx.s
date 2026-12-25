; =====================================================================================
; PEMU UART transmitter                                   fw/uart/uart_tx.s  (4 words)
; =====================================================================================
; Pins     TX = physical output pin (any of 0..14; default uo[0] = pin 8).
; Config   SHIFTCFG = OUT_LSB_FIRST | AUTOPULL | PULL_THRESH = frame length L (bits)
;          CLKDIV   = f_clk / (baud * T)           (fractional, set by the host driver)
; Data     TX FIFO words are *complete line frames*, LSB first, composed by the host:
;              bit 0 = start (0), bits 1..D = data, [parity], stop bit(s) = 1
;          so data bits (5..9), parity (N/E/O/M/S), 1/2 stop bits, break (all-zero frame)
;          and inverted polarity (INV=1, host inverts the frame) need no firmware change.
;          L = 1 + D + P + S <= 16  (max 1+9+1+2 = 13).
; Timing   one line bit = OUTB [T-2] (T-1 ticks) + JMP (1 tick) = T ticks.
;          Frames are sent back to back (zero idle between frames) while the FIFO has data;
;          when it is empty the autopull OUTB stalls with the line held at the stop level.
; Limits   T = 2..17 ticks/bit -> max baud = f_clk/2 = 25 MBd at 50 MHz (T=2, div=1);
;          the driver uses T=16 when possible (min baud f_clk/(16*65536) = 48 Bd).
;          Edge jitter is <= 1 system clock (fractional divider), independent of T.
; =====================================================================================
        .equ TX,  8             ; physical TX pin
        .equ T,   16            ; ticks per bit
        .equ INV, 0             ; 1 = inverted line (idle low)

        .cfg SHIFTCFG 0x00A5    ; OUT_LSB | AUTOPULL | PULL_THRESH 10 (8N1; driver overrides)

        .word 0x6000 | ((1 - INV) << 9) | (TX << 4)     ; SET TX (CLR TX if inverted): idle
        DRV  TX
loop:   OUTB TX [T-2]           ; one line bit, autopull a new frame when ocount == 0
        JMP  loop
