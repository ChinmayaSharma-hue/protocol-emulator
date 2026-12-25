# SPI firmware (`spi_master.s`, `spi_slave.s`, driver `spi.py`)

## SPI master — `spi_master.s` (47 / 64 words, one core)

| signal | default | allowed |
|---|---|---|
| MOSI | uio[0] (pin 0) | output pin 0..14 |
| SCK | uio[1] (pin 1) | output pin 0..14 |
| CS_N | uio[2] (pin 2) | output pin 0..14 |
| MISO | uio[3] (pin 3) | any readable pin |

Configuration: `SHIFTCFG` PULL/PUSH_THRESH = word size W (1..16), OUT/IN_LSB for LSB-first;
GPRs r3 = mode (bit0 CPHA, bit1 CPOL), r4 = fill word, r5 = W, r0 = 0.
All four modes share the bit loops: CPOL only selects the SCK idle level (both edges are
`TGL`), CPHA selects one of two 5-instruction bit loops.

```python
m = SpiMaster(host, core=2, mosi=0, sck=1, cs=2, miso=3, mode=0, bits=8,
              lsb_first=False, sck_hz=4e6)          # sck_hz="max" -> f_clk/6 (f_clk/7 CPHA1)
await m.setup()
rx = await m.transfer([0x9F, 0, 0, 0])              # full duplex, one CS frame
await m.transfer([0x03, 0, 0, 0], hold=True)        # keep CS low ...
data = await m.read(256)                            # ... clock out fill, collect MISO
await m.write([0x06]); await m.cs_assert(); await m.cs_release()
```

Command stream (TX FIFO): header word `[15] HOLD [14] NORX [13] NOTX [12] NOCS [11:0] count`
followed by `count` data words (unless NOTX). The RX FIFO gets one right-justified MISO
word per word (unless NORX). The driver pushes and pops concurrently, so transfers of any
length stream through the 4-deep FIFOs; when the host is slow SCK simply pauses (blocking
PULL/PUSH), which SPI allows.

Cycle budget per bit (t = leading edge tick):

| CPHA | ticks/bit | MOSI change | trailing edge | MISO sample |
|---|---|---|---|---|
| 0 | 6 (3 high / 3 low) | t−2 | t+3 | t+2 (pad value 2 clocks earlier) |
| 1 | 7 (3 / 4) | t+1 | t+3 | t+5 |

Per word ≈ 9 ticks of SCK idle, per command ≈ 10. Max **f_sck = f_clk/6 = 8.33 MHz**
(CPHA0) / **f_clk/7 = 7.14 MHz** (CPHA1) at 50 MHz; at that speed MISO must be valid on
the pad 3 clocks (60 ns) after its launching edge (verified with a device whose MISO
changes 2 clocks after it sees the edge). Min 127 Hz.

## SPI slave / device emulation — `spi_slave.s` (43 / 64 words, one core)

| signal | default | allowed |
|---|---|---|
| SCK, MOSI, CS_N | ui[0], ui[1], ui[2] (pins 16, 17, 18) | any readable pin |
| MISO | uio[0] (pin 0) | **uio pin** (released while CS_N is high) |

`LSH` (shift level) and `CPHA` are assembly-time parameters chosen from the mode.
TX FIFO = response words (fill word r4 when empty), RX FIFO = received MOSI words
(dropped when full; input is always shifted MSB first into the 16-bit ISR so an overflow
never misaligns later words, the driver bit-reverses for LSB-first).
SCK edges are followed with level `WAIT ... , TO` (timeout r6 = 32 ticks), so CS_N is
polled while waiting and MISO is released within ≈ 40 clocks of CS_N rising.

```python
s = SpiSlave(host, core=0, sck=16, mosi=17, cs=18, miso=0, mode=0, bits=8, fill=0xFF)
await s.respond([0xAB, 0xCD]); await s.setup(); words = await s.received(2)
```

Timing (div = 1): shift edge → MISO pad change ≈ 4–5 clocks; CS_N fall → MISO driven
≈ 4 clocks (first bit of a CPHA0 word is prepared before CS_N falls).
**Max f_sck ≈ f_clk/12 = 4.17 MHz** (half period ≥ 6 clocks, verified in the model;
5 clocks fails), **3.5 MHz recommended** (half period ≥ 7) for real pad delays.
Limitations: responses must be queued before the transaction (the host is far too slow to
react to a command byte inside a transaction); a transaction aborted in the middle of a
word leaves the bit count misaligned.

## Tests

* model `fw/spi/test_spi.py` (51 tests): 16 random master configs (mode, W 1..16, bit
  order, SCK), SCK waveform per mode, CS hold/read/write helpers, CS-only commands,
  40-word flow-controlled transfer, max SCK with slow MISO, 12 random slave configs, MISO
  release, 24-word streaming with concurrent host refill (all modes), slave max SCK
  (6 passes / 5 fails), RX overflow, front-door host, master→slave on-chip loopback.
* RTL `test/test_fw_spi.py` (3 tests): all 4 master modes with random W / bit order,
  hold + read, slave in modes 0 and 3.
