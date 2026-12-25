# PEMU build plan (deadline 2027-01-18 AoE)

Contract: `docs/ARCHITECTURE.md`. Each task owns its directories; cross-task
changes go through the spec's change log.

## Wave 1 — foundations (parallel)
| # | Task | Owns | Done when |
|---|------|------|-----------|
| 1 | RTL: core, FIFOs, IMEM, host SPI, regs, pinmux, top | `src/`, `test/` unit tests, `test/pemu_host.py` | cocotb unit tests pass, Verilator lint clean |
| 2 | Golden model (cycle-accurate ISS) + assembler/disassembler | `model/`, `asm/` | pytest suite passes, CRC known answers |
| 3 | PDK + synthesis/area scripts, SRAM research, formal tooling, info.yaml 8x4 | `synth/`, `formal/`, `docs/memory_options.md`, `info.yaml` | area report on real RTL vs 8x4 budget |

## Wave 2 — protocols & verification (parallel, after wave 1)
| # | Task | Owns |
|---|------|------|
| 4 | Core protocols: UART (TX/RX, any baud), SPI (master + slave, modes 0–3), I2C (master, open-drain, clock stretching) — firmware + host drivers + BFMs, run on ISS and RTL | `fw/uart`, `fw/spi`, `fw/i2c`, `test/models/`, `test/test_fw_*.py` |
| 5 | Differential random-constrained testing RTL vs ISS (lock-step at pins) + coverage | `test/test_diff.py`, `verif/` |
| 6 | Formal properties (FIFO, host SPI, pin ownership, timing determinism, no X on outputs) | `formal/` |

## Wave 3 — stretch & showcase (parallel)
| # | Task |
|---|------|
| 7 | JTAG, SWD, PS/2, 1-Wire, WS2812 |
| 8 | CAN (stuffing + CRC-15), USB low-speed (NRZI + stuffing + CRC5/16, diff pair), 10BASE-T TX (Manchester, diff pair, CRC-32) |
| 9 | Showcase: logic-analyzer/sniffer, UART↔SPI bridge via chain FIFO, glitch/pulse generator |

## Wave 4 — closure
| # | Task |
|---|------|
| 10 | Area/timing closure: memory implementation choice, IMEM depth tuning to fill 8x4, GDS via GitHub Actions, GL tests |
| 11 | Docs: `docs/info.md` datasheet, README, verification report |
