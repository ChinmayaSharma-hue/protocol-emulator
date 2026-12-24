"""End-to-end firmware on the model with board-level device models (UART, SPI, I2C, USB-like
NRZI + bit-stuffing + CRC16 loopback, chain bridge)."""
from conftest import P, make, run_halt


# --------------------------------------------------------------------------- UART TX
UART_TX = """
        .cfg SHIFTCFG 0x0081        ; OUT_LSB_FIRST, PULL_THRESH 8
        SET 0
        DRV 0
idle:   PULL
        CLR 0 [6]                   ; start bit: 7 + LDI = 8 ticks
        LDI r1, 8
bit:    OUTB 0 [6]                  ; 7 + DJNZ = 8 ticks
        DJNZ r1, bit
        SET 0 [5]                   ; stop: 6 + JMP + PULL = 8 ticks
        JMP idle
"""


def uart_decode(levels, period):
    out, i = [], 0
    while i < len(levels) - 1:
        if levels[i] == 1 and levels[i + 1] == 0:
            s = i + 1
            if s + int(9.5 * period) >= len(levels):
                break
            v = 0
            for k in range(8):
                v |= levels[s + int((k + 1.5) * period)] << k
            assert levels[s + int(9.5 * period)] == 1, "framing error"
            out.append(v)
            i = s + 9 * period
        else:
            i += 1
    return out


def test_uart_tx():
    chip = make(UART_TX, own=1)
    b = P.Bench(chip)
    b.record = []
    data = list(b"Hi!\x00\xff")
    while data or chip.cores[0].txf or b.record == [] or len(b.record) < 600:
        if data and len(chip.cores[0].txf) < 4:
            chip.push_tx(0, data.pop(0))
        b.tick()
    levels = [r[1] & 1 for r in b.record]
    assert uart_decode(levels, 8) == list(b"Hi!\x00\xff")


def test_uart_tx_with_clock_divider():
    chip = make(UART_TX, own=1, enable=False)
    chip.write_reg(0x02, 3)                       # 24 cycles per bit
    chip.enable(0)
    chip.push_tx(0, 0x5A)
    b = P.Bench(chip)
    b.record = []
    b.tick(400)
    assert uart_decode([r[1] & 1 for r in b.record], 24) == [0x5A]


# --------------------------------------------------------------------------- UART RX
UART_RX = """
        .cfg SHIFTCFG 0x080A        ; IN_LSB_FIRST, AUTOPUSH, PUSH_THRESH 8
start:  WAIT 16, FALL
        DELAY 21                    ; first sample at 1.5 bit times (24 ticks)
        LDI r1, 8
bit:    INB 16 [14]
        DJNZ r1, bit
        WAIT 16, 1                  ; stop bit
        JMP start
"""


def uart_waveform(data, period, idle=20):
    lv = [1] * idle
    for byte in data:
        lv += [0] * period
        for k in range(8):
            lv += [(byte >> k) & 1] * period
        lv += [1] * period
    return lv + [1] * idle


def test_uart_rx_back_to_back():
    chip = make(UART_RX, own=0)
    b = P.Bench(chip)
    wave = uart_waveform(b"PEMU\x81", 16)
    got = []
    for lvl in wave:
        b.ui_ext = lvl
        b.tick()
        r = chip.pop_rx(0)
        if r is not None:
            got.append(r)
    assert got == list(b"PEMU\x81")


# --------------------------------------------------------------------------- SPI master
SPI_MASTER = """
        .cfg SHIFTCFG 0x0888        ; MSB first, AUTOPUSH, PULL/PUSH_THRESH 8
        DRV 0                       ; MOSI
        DRV 1                       ; SCK
next:   PULL
        LDI r1, 8
bit:    OUTB 0 [1]
        SET 1 [2]
        INB 2
        CLR 1 [1]
        DJNZ r1, bit
        JMP next
"""


class SpiDevice(object):
    def __init__(self, reply):
        self.reply = list(reply)
        self.got = []
        self.sh_in = 0
        self.n = 0
        self.prev = 0
        self.tx = self.reply.pop(0)

    def __call__(self, b):
        sck = (b.uio_out >> 1) & 1
        if sck and not self.prev:
            self.sh_in = ((self.sh_in << 1) | (b.uio_out & 1)) & 0xFF
            self.n += 1
            if self.n == 8:
                self.got.append(self.sh_in)
                self.n = 0
        if not sck and self.prev:
            if self.n == 0:
                self.tx = self.reply.pop(0) if self.reply else 0
            else:
                self.tx = (self.tx << 1) & 0xFF
        self.prev = sck
        b.uio_ext_oe = 0b100
        b.uio_ext = ((self.tx >> 7) & 1) << 2


def test_spi_master_full_duplex():
    chip = make(SPI_MASTER, own=0b11)
    b = P.Bench(chip)
    dev = SpiDevice([0xC3, 0x5A, 0x01])
    b.hooks.append(dev)
    for w in (0xA5, 0x0F, 0x80):
        chip.push_tx(0, w)
    got = []
    for _ in range(800):
        b.tick()
        r = chip.pop_rx(0)
        if r is not None:
            got.append(r)
    assert dev.got == [0xA5, 0x0F, 0x80]
    assert got == [0xC3, 0x5A, 0x01]
    assert b.contention == 0


# --------------------------------------------------------------------------- I2C
I2C_WRITE = """
        .cfg SHIFTCFG 0x1080        ; OPEN_DRAIN, MSB first, PULL_THRESH 8
        CLR 0
        CLR 1
        HIZ 0
        HIZ 1
        PULL
        DRV 0 [3]                   ; START
        DRV 1 [3]
        LDI r1, 8
bit:    OUTB 0 [3]
        HIZ 1 [3]
        DRV 1 [1]
        DJNZ r1, bit
        HIZ 0 [3]                   ; release SDA for ACK
        HIZ 1 [3]
        TSTB 0                      ; C = SDA (0 = ACK)
        DRV 1 [3]
        MOV r2, FLAGS
        DRV 0 [3]
        HIZ 1 [3]
        HIZ 0 [3]                   ; STOP
        HALT
"""


class I2cDevice(object):
    def __init__(self, addr):
        self.addr = addr
        self.state = "idle"
        self.bits = 0
        self.n = 0
        self.got = []
        self.events = []
        self.prev = (1, 1)
        self.ack = False

    def __call__(self, b):
        lvl = b.uio_level()
        sda, scl = lvl & 1, (lvl >> 1) & 1
        psda, pscl = self.prev
        if scl and pscl and psda and not sda:
            self.events.append("S")
            self.state, self.n, self.bits = "addr", 0, 0
        elif scl and pscl and sda and not psda:
            self.events.append("P")
            self.state = "idle"
        elif scl and not pscl and self.state == "addr" and self.n < 8:
            self.bits = (self.bits << 1) | sda
            self.n += 1
            if self.n == 8:
                self.got.append(self.bits)
        elif not scl and pscl and self.state == "addr":
            if self.n == 8 and not self.ack:
                self.ack = (self.bits >> 1) == self.addr
                self.n = 9 if self.ack else 10
            elif self.ack:
                self.ack = False
        self.prev = (sda, scl)
        b.uio_ext_oe = 1 if self.ack else 0
        b.uio_ext = 0


def run_i2c(byte, dev_addr):
    chip = make(I2C_WRITE, own=0b11)
    b = P.Bench(chip)
    b.pullup = 0b11
    dev = I2cDevice(dev_addr)
    b.hooks.append(dev)
    chip.push_tx(0, byte)
    for _ in range(500):
        b.tick()
        if not chip.cores[0].en:
            break
    b.tick(5)
    assert not chip.cores[0].en
    return chip, dev


def test_i2c_address_ack():
    chip, dev = run_i2c(0xA0, 0x50)
    assert dev.events == ["S", "P"] and dev.got == [0xA0]
    assert chip.cores[0].r[2] & 2 == 0               # ACK


def test_i2c_address_nack():
    chip, dev = run_i2c(0xA2, 0x50)
    assert dev.got == [0xA2]
    assert chip.cores[0].r[2] & 2 == 2               # NACK (released, pulled up)


# --------------------------------------------------------------------------- USB-like link
USB_TX = """
        .cfg SHIFTCFG 0x2005        ; OUT_LSB, AUTOPULL, CRC_AUTO, 16-bit words
        .cfg CODEC 0xA5             ; NRZI_TX, STUFF_TX, run 6
        .cfg CRC_POLY 0xA001
        .cfg CRC_CFG 0x6F           ; width 16, reflected, init ones
        CRCINIT
        STUFFRST
        SET 0
        DRV 0
l:      OUTB 0 [2]
        JMP l
"""

USB_RX = """
        .cfg SHIFTCFG 0x200A        ; IN_LSB, AUTOPUSH, CRC_AUTO, 16-bit words
        .cfg CODEC 0xAA             ; NRZI_RX, STUFF_RX, run 6
        .cfg CRC_POLY 0xA001
        .cfg CRC_CFG 0x6F
        CRCINIT
        STUFFRST
        LDI r2, 2
        DELAY 4                     ; sample mid-bit (4 cycles per line bit)
l:      INB 0 [1]
        JMP ICZ, chk
        JMP l
chk:    DJNZ r2, l
        MOV r0, CRC_LO
        MOV RXF, r0
        HALT
"""


def test_usb_style_nrzi_stuff_crc_loopback():
    words = [0x7FF0, 0x0FC0]
    chip = P.Chip()
    chip.load_program(0, USB_TX)
    chip.load_program(1, USB_RX)
    chip.set_owner(1, 0)
    for w in words:
        chip.push_tx(0, w)
    chip.write_reg(0x44, 0b11)
    b = P.Bench(chip)
    b.tick(300)
    assert not chip.cores[1].en
    crc = 0xFFFF
    for w in words:
        for i in range(16):
            crc = P.crc_feed(crc, (w >> i) & 1, 0xA001, 16, True)
    assert chip.cores[0].crc == crc
    assert chip.cores[1].rxf == words + [crc]
    assert chip.cores[0].s == 1 and chip.cores[1].s == 1 and chip.cores[1].e == 0


# --------------------------------------------------------------------------- chain bridge
def test_uart_rx_to_chain_to_uart_tx_bridge():
    """Core 0 receives UART on ui0 and forwards bytes via CHAIN to core 1 which retransmits
    them on uio0 at a different baud rate -- a protocol bridge without the host."""
    rx = UART_RX.replace("        JMP start", "        PUSH nb\n        JMP start")
    rx = rx.replace(".cfg SHIFTCFG 0x080A", ".cfg SHIFTCFG 0x0802")   # no autopush
    rx = rx.replace("        PUSH nb\n", "        MOV r3, ISR\n        MOV CHAIN, r3\n"
                    "        LDI r3, 0\n        MOV ISR, r3\n")
    chip = P.Chip()
    chip.load_program(0, rx)
    chip.load_program(1, UART_TX)
    chip.set_owner(1, 1)
    chip.write_reg(0x44, 0b11)
    b = P.Bench(chip)
    b.record = []
    for lvl in uart_waveform(b"OK", 16) + [1] * 300:
        b.ui_ext = lvl
        b.tick()
    assert uart_decode([r[1] & 1 for r in b.record], 8) == list(b"OK")
