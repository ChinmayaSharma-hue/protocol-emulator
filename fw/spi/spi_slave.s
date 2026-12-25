; =====================================================================================
; PEMU SPI slave / device emulation                fw/spi/spi_slave.s  (43 words)
; =====================================================================================
; Pins     SCK, MOSI, CS_N = readable input pins (default ui[0..2] = 16, 17, 18);
;          MISO = uio pin (default uio[0]) -- released (high-Z) while CS_N is high.
; Config   SHIFTCFG = AUTOPULL | PULL_THRESH = W (1..16) | OUT_LSB_FIRST if LSB first.
;          Input is always shifted MSB first (ISR keeps the last 16 bits, so an RX FIFO
;          overflow never corrupts later words); the driver bit-reverses for LSB first.
;          CLKDIV = 1 (every clock is a tick: lowest latency).
; Mode     LSH = SCK level after the edge on which MISO changes: 0 for modes 0 and 3,
;          1 for modes 1 and 2; CPHA = mode & 1 (assembly-time parameters, the driver
;          picks them).
;          The first MISO bit of a CPHA=0 transaction is driven when CS_N falls (it is
;          already in the pin shadow); for CPHA=1 it is driven on the first SCK edge.
; GPRs     r4 = fill word sent when the TX FIFO is empty,  r6 = WAIT timeout (ticks) used to
;          poll CS_N while waiting for SCK edges (default 32),  r0 = 0.
; Host     TX FIFO: response words (one per W-bit word on MISO, consumed in order).
;          RX FIFO: every received MOSI word (low W bits valid); dropped when full.
; Timing   (div = 1, F = clock in which the synchronised SCK edge is seen = edge + 2)
;            shift edge  : WAIT done at F, OUTB at F+2 -> MISO pad changes ~edge + 4..5 clk
;            sample edge : INB at F+2, i.e. MOSI pad value ~edge + 2 clk
;          Word boundary work (FIFO check / fill, PUSH NB) is spread over the half periods.
;          Each half period must be >= 7 clocks: max f_sck ~ f_clk/14 = 3.5 MHz.
;          CS_N fall -> MISO driven: ~4 clocks (park: WAIT CS low, DRV), so the master
;          must leave >= 5 clocks between CS_N low and the first SCK edge.
;          CS_N rise -> MISO released within r6 + ~6 ticks (the WAIT timeout poll).
;          Responses must be queued before the core starts (or before the previous
;          transaction ends): the first bit of each word is prepared in advance.
; Note     In CPHA=0 modes the first bit of the *next* response word is driven at the last
;          shift edge of a word (as in any hardware SPI slave); if CS_N then ends the
;          transaction that word is kept and sent first in the next transaction.
;          A transaction aborted in the middle of a word leaves the bit count misaligned.
; =====================================================================================
        .equ SCK,  16
        .equ MOSI, 17
        .equ CS,   18
        .equ MISO, 0
        .equ LSH,  0            ; 0: modes 0/3   1: modes 1/2
        .equ LSA,  1-LSH        ; SCK level after the sampling edge
        .equ CPHA, 0            ; clock phase (mode & 1)

        .cfg SHIFTCFG 0x0084    ; AUTOPULL, PULL_THRESH 8 (driver overrides)

start:  HIZ   MISO
        WAIT  CS, HIGH          ; start on an idle bus (MISO released)
        JTXNE first             ; first word comes from the TX FIFO by autopull ...
        MOV   OSR, r4           ; ... or is the fill word
first:  .word (1 - CPHA) * (0x6A00 | (MISO << 4))    ; CPHA=0: OUTB MISO (first bit now)
        CALL  park              ; wait for CS_N low, drive MISO
        .word 0x4000 | (sh + (1 - CPHA) * (aft - sh))  ; JMP aft (CPHA=0) / sh (CPHA=1)
sh:     MOV   r7, r6
shw:    WAIT  SCK, LSH, TO      ; shift edge
        JC    tsh
        OUTB  MISO              ; next bit (autopull a new word when ocount == 0)
aft:    MOV   r7, r6
        JOCZ  last              ; that was the last bit of the word
sa:     WAIT  SCK, LSA, TO      ; sample edge
        JC    tsa
        INB   MOSI
        JMP   sh
last:   JTXNE sal               ; prepare the next word: autopull will fetch it ...
        MOV   OSR, r4           ; ... or send the fill word
sal:    WAIT  SCK, LSA, TO      ; sample edge of the last bit
        JC    tsal
        INB   MOSI
        PUSH  NB                ; word -> RX FIFO (dropped if full)
        JMP   sh
; ---- WAIT timeouts: poll CS_N, park while deselected, resume at the same WAIT
tsh:    TSTB  CS
        JNC   sh
        CALL  park
        JMP   sh
tsa:    MOV   r7, r6
        TSTB  CS
        JNC   sa
        CALL  park
        JMP   sa
tsal:   MOV   r7, r6
        TSTB  CS
        JNC   sal
        CALL  park
        JMP   sal
park:   HIZ   MISO
        WAIT  CS, LOW
        DRV   MISO
        MOV   r7, r6
        RET
