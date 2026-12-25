<!---

This file is used to generate your project datasheet. Please fill in the information below and delete any unused
sections.

You can also include images in this folder and reference them in the markdown. Each image must be less than
512 kb in size, and the combined size of all images must be less than 1 MB.
-->

## How it works

PEMU is a programmable protocol emulator. Instead of fixed UART/SPI/I2C peripherals it contains
**four small bit-engine cores** that run firmware with **cycle-exact timing**, so any wire protocol
that fits the timing and pin budget can be implemented in software after fabrication.

**Cores.** Each core has a private 64 x 16-bit instruction memory, eight 16-bit registers, Z/C flags,
a 16.8 fractional clock divider, a 4-word TX FIFO (host to core) and a 4-word RX FIFO (core to host).
Every instruction takes exactly `1 + delay` ticks; only instructions that wait on purpose (`WAIT` on a
pin, blocking FIFO access, event waits) take longer. There is no pipeline, cache or interrupt, so the
timing of a program can be computed on paper.

**Instruction set (16-bit).** Pin operations (`SET`, `CLR`, `TGL`, `DRV`, `HIZ`, `TSTB`), serial
shifting (`OUTB` sends one bit from the output shift register, `INB` samples one bit into the input
shift register), `WAIT` on a pin level or edge with optional timeout, `DELAY`, arithmetic and logic,
conditional jumps, `DJNZ` loops, `CALL`/`RET`, FIFO `PULL`/`PUSH`, and moves to special registers
(pin windows, CRC, timestamp, events, chain FIFO). Pin numbers are relative to a per-core `PINBASE`.

**Configurable line-coding hardware in the shift path.** Bits leaving through `OUTB` or arriving
through `INB` can pass through:

* a programmable CRC engine (any polynomial, width 1 to 32, normal or reflected),
* automatic bit-stuffing / destuffing (after N ones, USB/HDLC style, or N identical bits, CAN style),
* NRZI encoding and decoding,
* open-drain output (for I2C and other wired-AND buses),
* differential output pairs (an odd pin mirrors its even partner, inverted).

These keep firmware at one or two instructions per bit, even for protocols that need several of them.

**Pins and cooperation.** Each output pin has one owner core; every core can read every pin, so a core
can sniff traffic driven by another core or an external device. Cores can push data straight into the
next core's TX FIFO (the "chain"), and share 8 event flags, enabling protocol bridges (for example
UART in, SPI out) and man-in-the-middle setups without the host.

**Host interface.** The host loads programs, configures cores and exchanges data over an SPI slave
(mode 0, MSB first, SCK at most clk/8) on `ui[7]` CS_N, `ui[6]` SCK, `ui[5]` MOSI and `uo[7]` MISO.
Commands: `0x01` write register, `0x02` read register, `0x03`/`0x04` write/read instruction memory,
`0x05` push words to a core's TX FIFO, `0x06` pop words from its RX FIFO, `0x07` FIFO status.
Reading register `0x45` returns the chip ID `0x5E10`.

Full specification: `docs/ARCHITECTURE.md` in the project repository.

## How to test

1. Reset the chip and drive `ui[7]` (CS_N) high. Use the demo board's RP2040/RP2350 (or any SPI
   master) as host, with SCK at most 1/8 of the project clock (6 MHz at 50 MHz).
2. Check the link: send `02 45 00 00 00` and read `5E 10` back on MISO in the last two bytes.
3. Load a program, for example the 4-word UART transmitter from `fw/uart/uart_tx.s`, with command
   `0x03` (core, address, then 16-bit words), write the core's clock divider and shift configuration
   with command `0x01`, then set the core's `CTRL.EN` bit (register `0x00` for core 0).
4. Push data with command `0x05` and watch the protocol pin with a logic analyzer or a USB-UART adapter.
   Received data is read back with command `0x06`.

The repository's Python drivers (`fw/uart`, `fw/spi`, `fw/i2c`) build the firmware, compute the
clock-divider settings and run the whole sequence. `fw/demo` runs a UART transmitter and receiver,
an SPI master and an I2C master at the same time:

| Function | Pin |
|---|---|
| UART TX / RX | `uo[4]` / `ui[3]` |
| SPI CS_N, MOSI, MISO, SCK | `uio[0]`, `uio[1]`, `uio[2]`, `uio[3]` |
| I2C SCL / SDA (open drain, needs pull-ups) | `uio[6]` / `uio[7]` |

## External hardware

* An SPI host to load programs (the Tiny Tapeout demo board's microcontroller works).
* Target devices for the protocol under test, for example a USB-UART adapter, an SPI flash or sensor
  PMOD, or an I2C sensor PMOD (I2C needs pull-up resistors on SCL and SDA).
* A logic analyzer is useful to observe the generated waveforms.
