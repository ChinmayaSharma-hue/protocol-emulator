; =====================================================================================
; PEMU I2C target (device emulation)        fw/i2c/i2c_target.s  (62 words)
; =====================================================================================
; Pins     SDA, SCL = uio pins (open drain, external pull-ups). Default uio[0], uio[1].
;          PINBASE must be 0 and SDA, SCL < 16 (both are read atomically with MOV PINS).
; Config   SHIFTCFG = OPEN_DRAIN | PULL_THRESH 8, MSB first.  CLKDIV = 1.
; GPRs     r5 = 0x100 | (own 7-bit address << 1), r4 = 1, r0 = 0.
; Host     RX FIFO (master -> us):
;            0x1aa  address byte matched (aa = addr<<1 | R/W): start of a transaction
;            0x0dd  data byte written by the master (always ACKed)
;            0x1FF  STOP seen during an addressed write (a repeated START is implied
;                   by the next 0x1aa marker)
;          TX FIFO (us -> master): bytes returned on reads.  If the FIFO is empty when
;          the master wants a byte, SCL is held low (clock stretching) until the host
;          pushes one -- the host is in the loop without ever losing a bit.  An RX FIFO
;          that is full also stretches SCL instead of dropping data.
; Timing   SCL high phases are polled with MOV PINS (SDA and SCL sampled in the same
;          clock, 6 ticks per poll) to separate data bits from START/STOP; data is
;          sampled 3 ticks after SCL is seen high and driven right after SCL is seen low.
;          At div = 1: poll period 120 ns -> standard and fast mode (400 kHz) with
;          margin; Fm+ (1 MHz, tHIGH >= 260 ns) works with the PEMU master (tHIGH 400+ ns).
; Limits   7-bit addressing, single address, no general call; every written byte ACKed.
; =====================================================================================
        .equ SDA, 0
        .equ SCL, 1

        .cfg SHIFTCFG 0x1080    ; OPEN_DRAIN | PULL_THRESH 8

init:   MOV   PINS, r0          ; out = 0 on every pin of this core (open drain) ...
        MOV   PINDIR, r0        ; ... and everything released
idle:   WAIT  SDA, FALL         ; START = SDA falls while SCL is high
        TSTB  SCL
        JNC   idle
start:  WAIT  SCL, LOW
        MOV   ISR, r4           ; r4 = 1: after 8 bits ISR = 0x100 | address byte
        CALL  rxbyte            ; address byte
        MOV   r3, ISR
        MOV   r2, r3
        XOR   r2, r5            ; r5 = 0x100 | addr << 1
        SHRI  r2, 1
        JNZ   idle              ; not for us: wait for the next START
        CALL  push3             ; 0x1aa marker
        BTST  r3, 0
        JNZ   rd
wr:     CALL  ack
        CALL  rxbyte            ; data byte (or START/STOP -> handlers)
        CALL  push3
        JMP   wr
rd:     CALL  ack
rnext:  DRV   SCL               ; ---- master reads: hold SCL low (stretch) until the
        PULL                    ;      host has queued a byte in the TX FIFO
        HIZ   SCL
rbits:  LDI   r1, 8
tb:     OUTB  SDA               ; SCL is low here
        WAIT  SCL, HIGH
        WAIT  SCL, LOW
        DJNZ  r1, tb
        HIZ   SDA               ; master's ACK slot
        WAIT  SCL, HIGH
        TSTB  SDA               ; C = 1: NACK -> done (STOP / repeated START follows)
        JC    idle
        WAIT  SCL, LOW          ; (WAIT clears C, so test it first)
        JMP   rnext
; ---- receive one byte into ISR, watching for START/STOP during every SCL high phase
rxbyte: LDI   r1, 8
rb:     WAIT  SCL, HIGH
        DELAY 1
        MOV   r6, PINS          ; snapshot: SDA level during this SCL high phase
        INB   SDA               ; data bit
hp:     MOV   r2, PINS          ; poll SDA and SCL in the same clock
        BTST  r2, SCL
        JZ    lo                ; SCL low: normal bit
        XOR   r2, r6
        BTST  r2, SDA
        JZ    hp                ; SDA unchanged
        BTST  r6, SDA           ; SDA moved while SCL high:
        JNZ   start             ;   1 -> 0 : repeated START
        LDI   r3, 0x1FF         ;   0 -> 1 : STOP -> report it
        MOV   RXF, r3
        JMP   idle
lo:     DJNZ  r1, rb
        RET
; ---- helpers
push3:  DRV   SCL               ; hold SCL low while pushing (stretch if RX FIFO full)
        PUSH                    ; ISR -> RX FIFO, ISR cleared
        HIZ   SCL
        RET
ack:    DRV   SDA               ; ACK: pull SDA during the 9th clock
        WAIT  SCL, HIGH
        WAIT  SCL, LOW
        HIZ   SDA
        RET
