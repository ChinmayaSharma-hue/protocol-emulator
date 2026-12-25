# PEMU firmware

Protocol firmware for the PEMU bit-engine cores (contract: `docs/ARCHITECTURE.md`), with
host-side Python drivers that run unchanged against the golden model and the RTL.

| program | words / 64 | cores | max speed @ 50 MHz | doc |
|---|---|---|---|---|
| `uart/uart_tx.s` | 4 | 1 | 25 MBd (T=2); 3.125 MBd at T=16 | [uart](uart/README.md) |
| `uart/uart_rx.s` | 22 | 1 | 6.25 MBd (8x oversampling) | [uart](uart/README.md) |
| `spi/spi_master.s` | 47 | 1 | 8.33 MHz (CPHA0) / 7.14 MHz (CPHA1) | [spi](spi/README.md) |
| `spi/spi_slave.s` | 43 | 1 | 4.17 MHz verified, 3.5 MHz recommended | [spi](spi/README.md) |
| `i2c/i2c_master.s` | 61 | 1 | 1 MHz Fm+ (2.5 MHz absolute) | [i2c](i2c/README.md) |
| `i2c/i2c_target.s` | 62 | 1 | 1 MHz with the PEMU master | [i2c](i2c/README.md) |

```
fw/lib/host.py      abstract async host: ModelHost (backdoor / front-door SPI), CocotbHost
fw/lib/fwbuild.py   build(path, **equ): .include + .equ overrides + assemble; clkdiv(); load()
fw/lib/sim.py       model_bench(): chip + Bench + test/models Board for pytest
fw/<proto>/*.s      firmware (header: pins, config, timing math, limits)
fw/<proto>/*.py     driver classes + model-level pytest
fw/demo/            all three protocols at once
test/models/        bus-functional models shared by pytest and cocotb (board, uart, spi, i2c)
test/test_fw_*.py   the same firmware + drivers + BFMs on the RTL (cocotb, real SPI host pins)
```

## How the pieces fit

* **Firmware sources are templates**: pins, polarity and ticks per bit are `.equ`
  constants that the driver overrides at build time (`build(path, TX=12, T=16)`), so each
  program works on any pins without PINBASE juggling. `.include "file"` is also supported
  by the preprocessor for shared snippets.
* **Speeds come from the fractional divider**: every program has a fixed number of ticks
  per bit and the driver computes `CLKDIV_INT/FRAC = f_clk / (ticks_per_bit · rate)`.
* **One driver, three hosts**: drivers are written as coroutines against 7 host primitives
  (`write_reg, read_reg, write_imem, push, pop, status, wait`). `ModelHost(bench)` uses the
  model's backdoor (instant access, fast firmware development), `ModelHost(bench, spi=True)`
  clocks every access through the chip's host-SPI pins (`pemu_iss.HostDriver`), and
  `CocotbHost(PemuHost(dut))` does the same on the RTL. With the model hosts nothing ever
  suspends, so `fw.lib.host.run(coro)` calls a driver synchronously.
* **Configuration that is not a register** (bit counts, modes, fill words, timeouts) is
  preset in GPRs via `DBG_SEL`/`DBG_DATA` before the core is started.
* **BFMs are pure Python, one call per clock** (`dev.tick(levels)`, `dev.oe/out`), resolved by
  `test/models/board.py` (wired-AND, pull-ups, contention counter), attached to the model with
  `attach_model(bench, board)` or to the RTL with `start_cocotb(dut, pemu_host, board)`.

## Demo: all three at once (`demo/demo.py`)

| core | program | pins |
|---|---|---|
| 0 | UART TX | TX = uo[4] (pin 12) |
| 1 | UART RX | RX = ui[3] (pin 19) |
| 2 | SPI master | CS_N uio[0], MOSI uio[1], MISO uio[2], SCK uio[3] (PMOD type 2A top row) |
| 3 | I2C master | SCL uio[6], SDA uio[7] (open drain, PMOD type 6A bottom row) |

Pin usage (pin-space index → function); 8 of the 20 protocol pins:

| pin | TT pin | use | pin | TT pin | use |
|---|---|---|---|---|---|
| 0 | uio[0] | SPI CS_N | 8–11 | uo[0..3] | free |
| 1 | uio[1] | SPI MOSI | 12 | uo[4] | UART TX |
| 2 | uio[2] | SPI MISO | 13, 14 | uo[5], uo[6] | free |
| 3 | uio[3] | SPI SCK | 16–18 | ui[0..2] | free |
| 4, 5 | uio[4], uio[5] | free | 19 | ui[3] | UART RX |
| 6 | uio[6] | I2C SCL | 20 | ui[4] | free |
| 7 | uio[7] | I2C SDA | 21–23 | ui[5..7] | host SPI (fixed) |

```python
d = Demo(host, baud=1_000_000, spi_hz=4e6, i2c_hz=400_000)
await d.setup()                        # loads 4 cores, starts them in one clock (GCTRL)
await d.uart.write(b"PEMU"); await d.spi.transfer([0x9F, 0, 0, 0]); await d.i2c.scan()
```

Other combinations shown in the tests: on-chip UART loopback (RX core reads the TX pin),
SPI master → SPI slave on one chip (the slave core listens to the master's uio pins), PEMU
I2C master ↔ PEMU I2C target on two chips.

## Running the tests

```sh
.venv/bin/python -m pytest fw -q                 # model level (golden model + BFMs), ~1 min
cd test && make                                  # RTL default suite (core/ISA tests)
cd test && make fw                               # firmware RTL tests: uart, spi, i2c, demo (~1.5 min)
```

## Spec / RTL observations (no RTL or spec changes made)

* `WAIT` always writes C (0 on success): test a `TSTB` result before the next `WAIT`
  (this bit the I2C target during development).
* RX FIFO depth 4 + host SPI at clk/8 means the host is the bottleneck: firmware uses
  non-blocking `PUSH NB` (UART RX, SPI slave) or clock stretching / SCK pausing (I2C, SPI
  master) so that a slow host never breaks protocol timing.
* 64 words is enough for each protocol separately, but tight for I2C (61 and 62 words);
  the I2C target needed restructuring (ISR preset trick for the address marker, `MOV PINS`
  /`PINDIR` for init) to fit.
* There is no "clear ocount" operation: a partially shifted word can only be abandoned with
  `MOV OSR` (reload) or RESTART, which is why the SPI slave cannot re-align after a
  transaction aborted mid-word.
* Pin ownership is per pin, so two cores cannot both drive an open-drain line; on-chip
  I2C master ↔ target loopback is impossible (SPI/UART loopbacks work since only one core
  drives each pin).
