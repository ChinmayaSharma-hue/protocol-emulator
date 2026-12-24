# UART firmware (`uart_tx.s`, `uart_rx.s`, driver `uart.py`)

Two independent programs, one core each (TX and RX can run on any core, or be used
alone). Both are assembled per configuration by the driver (pins and ticks/bit are
`.equ` parameters), the baud rate is set with the fractional clock divider.

| program | words | core config | GPRs |
|---|---|---|---|
| `uart_tx.s` | 4 / 64 | `SHIFTCFG` = OUT_LSB, AUTOPULL, PULL_THRESH = frame length | — |
| `uart_rx.s` | 22 / 64 | `SHIFTCFG` = IN_LSB | r6 = data+parity bits, r0 = 0, r5 = overrun count |

## Pins

| signal | default | allowed |
|---|---|---|
| TX | uo[0] (pin 8) | any output-capable pin 0..14 |
| RX | ui[0] (pin 16) | any readable pin (0..14, 16..23) — reading the TX pin gives an on-chip loopback |

## Configuration (driver)

```python
u = Uart(host, tx_core=0, rx_core=1, tx_pin=8, rx_pin=16, baud=115200,
         data_bits=8, parity="N", stop_bits=1, invert=False)
await u.setup(); await u.write(b"hi"); frames = await u.read(2)   # [(value, fe, pe)]
await u.send_break(2); n = await u.overruns()
```

* data bits 5..9, parity N/E/O/M/S, 1 or 2 stop bits, inverted TX (`invert=True`), break.
* **TX words are complete line frames** composed by the host (start, data LSB first,
  parity, stop bits), so every frame format is the same 4-instruction program. The frame
  length (≤ 16 bits; max used 13) is the autopull threshold.
* **RX words**: bits [N-1:0] = data then parity (N = data + parity bits), bit 15 = framing
  error. Parity is checked by the driver (`decode`). A break is reported once as
  value 0 + FE; the receiver then waits for the line to go idle.

## Timing / cycle budget

TX: one bit = `OUTB [T-2]` + `JMP` = T ticks. Frames go out back to back; with an empty
FIFO the autopull `OUTB` stalls with the line at the stop level. T = 16 by default (2..17
allowed), `CLKDIV = f_clk / (baud·T)`.

RX (T ticks per bit, 8 ≤ T ≤ 16 → 8x..16x oversampling, `e` = tick the level-WAIT sees the
start bit):

| tick | instruction | purpose |
|---|---|---|
| e | `WAIT RX, LOW` | start bit seen (edge in (e-1, e]) |
| e+T/2-1 | `TSTB RX` / `JC hunt` | start-bit centre check (glitch rejection) |
| e+T/2-1+kT | `INB RX [T-2]` / `DJNZ` | data/parity bit k = 1..N |
| s = e+T/2-1+(N+1)T | `TSTB RX` | stop bit → C (framing check) |
| s+2 | `PUSH NB` | frame to RX FIFO (dropped + r5++ if full) |
| s+4 | `WAIT RX, LOW` | hunting again; next start edge is due at ≈ s+T/2+0.5 |

## Speeds (50 MHz clock)

| | min | max | verified |
|---|---|---|---|
| TX | 48 Bd (T=16, div 65535) | **25 MBd** (T=2, div 1) | 25 MBd, 12.5 MBd in model; 3.125 MBd on RTL |
| RX | 48 Bd | **6.25 MBd** (T=8, div 1) | 6.25 MBd ±1 % in model; 3.125 MBd on RTL |

Peer baud-rate tolerance, 8N1, frames back to back (model sweep, 0.5 % steps):
T = 16: −4.5 % … +4.0 %; T = 8 (6.25 MBd): −3.5 % … +2.5 %.
Bit edges jitter by ≤ 1 system clock (fractional divider), independent of T.

## Tests

* model: `fw/uart/test_uart.py` (39 tests: random configs TX/RX, ±2/3 % mismatch both
  directions, framing error, break, parity error, glitch, overrun, 9-bit/2-stop, inverted,
  back-to-back rate, max baud, on-chip loopback, front-door SPI host)
* RTL: `test/test_fw_uart.py` (3 tests through the real host-SPI pins)
