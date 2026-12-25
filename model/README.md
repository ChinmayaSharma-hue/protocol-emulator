# PEMU golden model + assembler

Python 3.9+, stdlib only. Contract: `docs/ARCHITECTURE.md` (incl. change log v1.1/v1.2).

## Assembler — `asm/pemu_asm.py`

```sh
python asm/pemu_asm.py prog.s -o prog.json      # writes prog.json {"imem","cfg"} + prog.hex
python asm/pemu_asm.py prog.s --listing
python asm/pemu_asm.py --disasm prog.hex
```
```python
from pemu_asm import assemble, disassemble
r = assemble(open("prog.s").read())   # {"imem": [...], "cfg": {...}, "labels", "srcmap"}
disassemble(0x6232)                   # 'SET 3 [2]'; any word round-trips (reserved -> .word)
```
Syntax: labels `name:`, `;` comments, `.org .equ .reg .word .cfg`, delay suffix `[n]`
on SYS/PIN/WAIT, expressions with `+ - * / % << >> & | ^ ~ ()`. Aliases: `JMP label`,
`JZ JNZ JC JNC JTXNE JRXNF JOCZ JICZ JS JE`, `MOV rd, imm`→LDI, `ADD/SUB rd, imm`→ADDI,
`CMP rd, imm`→CMPI, `INC/DEC/SUBI`, `NOT/SHL/SHR/SWAPB/BREV rd` (= rd, rd),
`WAIT p, RISE|FALL|HIGH|LOW [, TO]`, `PULL nb`, `MOV rd, SPR` / `MOV SPR, rs`.
`.cfg` takes register names (SHIFTCFG, CODEC, CRC_CFG, CLKDIV_INT, …) plus pseudo-regs
`CRC_POLY` (32-bit) and `OWN` (physical pin mask the loading core should own).

## Model — `model/pemu_iss.py`

```python
import pemu_iss as P
chip = P.Chip()
uo, uio_out, uio_oe = chip.step(ui_in, uio_in)     # one clock edge, pin-exact
```
Backdoor (fast firmware development): `load_program(core, src_or_asm, enable=False)`,
`load_imem`, `write_reg/read_reg` (host register semantics, effective immediately; a STEP
write runs one cycle), `enable/disable/restart_core/single_step`, `push_tx/pop_rx`,
`write_gpr/read_gpr`, `set_owner(mask, core)`, `run(n, ui_in, uio_in)`, `run_until(cond)`,
`inject_host(reg_write=, imem_write=, push=, pop=)` (make the next cycle behave exactly as an SPI
completion cycle — use it to mirror RTL host traffic in lock-step), `trace = fn(cycle, core,
pc, ins, completed)`.

Inspection: `chip.cores[i]` (pc, r, z/c/s/e, osr/isr/ocount/icount, txf/rxf, crc, run, …),
`core_state(i)` (dict), `debug_reads(i)` = `(STATUS, DBG_DATA[0..14])` exactly as the host
would read them from the RTL, `snapshot()`.

Board / front door: `Bench(chip)` resolves uio pads (chip drive, external drive wired-AND,
pull-ups), holds host SPI pins and per-cycle device hooks; `HostDriver(bench, half=4)` talks to
the SPI slave through the pins (`write_reg, read_reg, write_imem, read_imem, push_tx, pop_rx,
status, dbg_read, load_program`).

Helpers: `shiftcfg(...)`, `codec(...)`, `crc_cfg(width, reflect, init_ones)`, `crc_feed`,
`reflect_bits`.

## Differential testing against RTL

Implemented in `test/test_diff.py` + `test/diff_gen.py` (run `make diff` in `test/`); see
`verif/README.md` for methodology, soak runs, coverage and the mismatches found (all resolved,
recorded in docs/ARCHITECTURE.md change log v1.3).

## Tests

```sh
.venv/bin/python -m pytest model/tests -q
```
