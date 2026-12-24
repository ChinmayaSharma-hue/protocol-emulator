# I2C firmware (`i2c_master.s`, `i2c_target.s`, driver `i2c.py`)

## I2C master — `i2c_master.s`

61 / 64 words, one core. Open drain: the pins' output value stays 0 and the core only
switches output-enable (`DRV` = pull low, `HIZ` = release, `OUTB` in OPEN_DRAIN shift mode
= release for 1 / pull for 0). External pull-ups are required.

| signal | default | allowed |
|---|---|---|
| SDA | uio[0] (pin 0) | uio pin 0..7 |
| SCL | uio[1] (pin 1) | uio pin 0..7 |

Config: `SHIFTCFG` = OPEN_DRAIN | PULL_THRESH 9 | PUSH_THRESH 9 (MSB first),
`CLKDIV = f_clk / (20·f_scl)`; GPRs r6 = clock-stretch timeout (ticks), r0 = 0.

## Host command protocol

Every byte is a **9-bit transfer**: the 8 data bits plus the ACK bit are shifted out
open-drain and the bus is sampled on every SCL high, so writes and reads use the same
loop. Write = `(byte << 1) | 1` (release SDA for the ACK), read+ACK = `0x1FE`,
read+NACK = `0x1FF`.

TX FIFO command word:

| bits | meaning |
|---|---|
| [8:0] | 9-bit payload |
| [9] START | (repeated) START before the transfer |
| [10] STOP | STOP after the transfer |
| [11] XFER | clock the payload (otherwise START/STOP only) |
| [12] ABORT_ON_NACK | if the ACK bit reads 1: STOP and skip the rest of the transaction |

RX FIFO result per XFER: `[8:1]` byte seen on SDA (read data, or the written byte —
a mismatch means arbitration was lost), `[0]` ACK bit seen (0 = ACK). A clock-stretch
timeout pushes `0x8000` and releases the bus. After a timeout or an abort, commands are
discarded until the next word with START set, so the host can always pipeline whole
transactions.

```python
i2c = I2cMaster(host, core=3, sda=0, scl=1, freq=400_000, timeout_us=10_000)
await i2c.setup()
await i2c.write(0x50, [0x00, 0x11, 0x22])          # raises I2cNack / I2cTimeout
data = await i2c.write_read(0x50, [0x00], 2)       # repeated START
devices = await i2c.scan(); await i2c.recover()    # 9 clocks + STOP after a stuck bus
res = await i2c.run_cmds([START | wr..., ...])     # raw command words
```

## Timing / cycle budget (20 ticks per bit)

| tick | instruction | |
|---|---|---|
| t0 | `DRV SCL [3]` | SCL low |
| t4 | `OUTB SDA [5]` | data changes 4 ticks after SCL fall (tHD;DAT, tVD;DAT) |
| t10 | `MOV r7, r6` | reload stretch timeout |
| t11 | `HIZ SCL` | release SCL (tLOW = 11 ticks, tSU;DAT = 7 ticks) |
| t12 | `WAIT SCL, HIGH, TO` / `JC tmo` | clock stretching / synchronisation |
| t18 | `INB SDA` | sample |
| t19 | `DJNZ` | next bit, tHIGH = 8 ticks after SCL is seen high |

START: tSU;STA 11 ticks, tHD;STA 10; STOP: tSU;STO 9, tBUF 11.

| f_scl | div | tLOW | tHIGH (min measured) | spec min tLOW / tHIGH |
|---|---|---|---|---|
| 100 kHz | 25 | 5.5 µs | 4.5 µs | 4.7 / 4.0 µs |
| 400 kHz | 6.25 | 1.36 µs | 1.12 µs | 1.3 / 0.6 µs |
| 1 MHz (Fm+) | 2.5 | 0.54 µs | 0.46 µs | 0.5 / 0.26 µs |

The input synchroniser and stretching only lengthen the high phase; the in-byte bit rate
is checked to be within 85..100 % of the nominal frequency. Between bytes SCL stays low
for about one extra bit time (command decode, FIFO waits) — legal, the master holds SCL.
Absolute max f_scl = f_clk/20 = 2.5 MHz.

## I2C target / device emulation — `i2c_target.s` (62 / 64 words, one core)

Answers one 7-bit address, ACKs every written byte, and moves the data through the FIFOs:

| RX FIFO word | meaning |
|---|---|
| `0x1aa` | address matched (`aa` = addr<<1 \| R/W): start of a transaction |
| `0x0dd` | byte written by the master |
| `0x1FF` | STOP after an addressed write (a repeated START shows up as the next `0x1aa`) |

TX FIFO = bytes returned on reads. **The host is in the loop without losing bits**: when a
read finds the TX FIFO empty, or an event finds the RX FIFO full, the target holds SCL low
(clock stretching) until the host has caught up. START/STOP are told apart from data by
polling SDA and SCL atomically (`MOV PINS`) during every SCL high phase (6 ticks/poll at
div = 1 → 120 ns). Tested from 200 kHz to 1 MHz against a BFM master and against the PEMU
master firmware running on a second (modelled) chip.

```python
t = I2cTargetEmu(host, core=1, sda=0, scl=1, addr=0x42)
await t.setup(); await t.respond([0x10, 0x20]); ev = await t.events()
# [("start", 0), ("data", 0x05), ("start", 1), ...]
```

## Limitations

* Master: no multi-master arbitration handling in firmware (the host can compare the
  readback byte with what it wrote); 61 of 64 words used.
* Target: 7-bit single address, no general call, always ACKs data (no NACK injection);
  a STOP is reported with a blocking push while SCL is high (if the RX FIFO is full at
  that moment the next START can be missed). 62 of 64 words used.
* The master and target cannot share pins on one chip (pin ownership is per core); a
  self-test needs two chips or an external wire between two uio pairs.

## Tests

* model `fw/i2c/test_i2c.py` (30 tests). Master: write + repeated-START read with event check,
  pointer reads, address NACK abort (firmware STOP), data NACK mid-write, read NACK,
  clock stretching (40/300 clocks on ACK, 25 on every bit), stretch timeout + bus recovery,
  bus timing at 100k/400k/1M against the spec, scan with 3 targets, raw command words,
  6 randomised traffic runs, front-door host.
  Target: write/read at 200k/417k/1M, other addresses ignored, stretch until the host
  responds, stretch on RX FIFO full (no drops), PEMU master ↔ PEMU target on two chips.
* RTL `test/test_fw_i2c.py` (3 tests): 1 MHz with stretching, NACK + timeout + recovery
  at 400 kHz, target emulation with host-in-the-loop stretching.
