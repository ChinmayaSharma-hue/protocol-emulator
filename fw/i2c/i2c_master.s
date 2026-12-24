; =====================================================================================
; PEMU I2C master                                 fw/i2c/i2c_master.s  (61 words)
; =====================================================================================
; Pins     SDA, SCL = uio pins (open drain: out=0, the core only toggles output-enable);
;          external pull-ups.  Default SDA = uio[0], SCL = uio[1].
; Config   SHIFTCFG = OPEN_DRAIN | PULL_THRESH 9 | PUSH_THRESH 9, MSB first.
;          CLKDIV = f_clk / (20 * f_scl)  (one bit = 20 ticks; 100k: 25, 400k: 6.25, 1M: 2.5)
; GPRs     r6 = clock-stretch timeout in ticks (per SCL high wait), r0 = 0
; Host     TX FIFO command words:
;            [8:0]  payload, shifted MSB first as 9 bits: (byte << 1) | ack_bit
;                   write: (data << 1) | 1  (release SDA for the target's ACK)
;                   read : 0x1FE = read + ACK,  0x1FF = read + NACK (last byte)
;            [9]  START (or repeated START) before the transfer
;            [10] STOP after the transfer
;            [11] XFER: clock the 9 payload bits (else START/STOP only)
;            [12] ABORT_ON_NACK: if the ACK bit reads 1, send STOP and skip the rest
;                 of the transaction
;          RX FIFO, one word per XFER:  [8:1] byte seen on SDA, [0] ACK bit seen (0 = ACK)
;            timeout (SCL held low > r6 ticks): word 0x8000, bus released.
;          After a timeout or an ABORT_ON_NACK abort, commands are discarded until the
;          next word with START set (the next transaction).
; Timing   bit (ticks, t0 = SCL pulled low):  t4 SDA changes (OUTB), t11 SCL released,
;          t12 WAIT for SCL high (clock stretching, timeout r6), t18 SDA sampled (INB),
;          t20 SCL low.  tLOW = 11 ticks, tHIGH = 8 ticks after SCL is seen high.
;            100 kHz: tLOW 5.5 us, tHIGH 4.0 us   400 kHz: 1.375 / 1.0 us
;            1 MHz  : tLOW 0.55 us, tHIGH 0.40 us  (meets Fm+ 0.5 / 0.26 us)
;          START: tSU;STA 11 ticks, tHD;STA 10 ticks; STOP: tSU;STO 9, tBUF 11 ticks.
;          Stretching (and the input synchroniser) only lengthen the high phase.
;          Between bytes SCL stays low ~1 bit longer (command decode, FIFO waits).
; Limits   max f_scl = f_clk/20 = 2.5 MHz (div = 1); the driver supports 1 MHz Fm+.
; =====================================================================================
        .equ SDA, 0
        .equ SCL, 1

        .cfg SHIFTCFG 0x1990    ; OPEN_DRAIN | PUSH_THRESH 9 | PULL_THRESH 9

init:   CLR   SDA               ; out = 0 forever: only oe is switched
        CLR   SCL
        HIZ   SDA
        HIZ   SCL
cmd:    MOV   r2, TXF           ; next command (blocking: SCL is held low meanwhile)
disp:   BTST  r2, 9             ; ---- START / repeated START
        JZ    c1
        HIZ   SDA [3]           ; release SDA (SCL may be low after a byte)
        MOV   r7, r6
        HIZ   SCL
        WAIT  SCL, HIGH, TO
        JC    tmo
        DELAY 9                 ; tSU;STA
        DRV   SDA [9]           ; START, tHD;STA
c1:     BTST  r2, 11            ; ---- 9-bit transfer
        JZ    c2
        MOV   OSR, r2           ; low 9 bits, ocount = 9
        LDI   r1, 9
bit:    DRV   SCL [3]           ; t0   SCL low
        OUTB  SDA [5]           ; t4   data (open drain)
        MOV   r7, r6            ; t10
        HIZ   SCL               ; t11  release SCL
        WAIT  SCL, HIGH, TO     ; t12  clock stretching
        JC    tmo
        DELAY 3
        INB   SDA               ; t18  sample
        DJNZ  r1, bit           ; t19
        DRV   SCL [3]           ; SCL low after the ACK bit
        HIZ   SDA               ; release SDA (after a read ACK)
        MOV   r3, ISR
        PUSH                    ; result (blocking)
        BTST  r2, 12            ; abort on NACK?
        JZ    c2
        BTST  r3, 0
        JNZ   abort
c2:     BTST  r2, 10            ; ---- STOP
        JZ    cmd
        CALL  stop
        JMP   cmd
abort:  CALL  stop
skip:   MOV   r2, TXF           ; discard the rest of the transaction
        BTST  r2, 9
        JZ    skip
        JMP   disp
tmo:    HIZ   SDA               ; clock-stretch timeout: release the bus, report
        HIZ   SCL
        LDI   r3, 1
        RORI  r3, 1             ; 0x8000
        MOV   RXF, r3
        MOV   ISR, r0
        JMP   skip
stop:   DRV   SCL [3]           ; SCL low before moving SDA
        DRV   SDA [3]
        MOV   r7, r6
        HIZ   SCL
        WAIT  SCL, HIGH, TO
        JC    tmo
        DELAY 8                 ; tSU;STO
        HIZ   SDA               ; STOP
        DELAY 10                ; tBUF
        RET
