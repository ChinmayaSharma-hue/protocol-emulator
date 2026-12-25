import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
for p in (os.path.join(ROOT, "model"), os.path.join(ROOT, "asm")):
    if p not in sys.path:
        sys.path.insert(0, p)

import pemu_iss as P  # noqa: E402
from pemu_asm import assemble  # noqa: E402


def make(src, core=0, chip=None, enable=True, own=0x7FFF, regs=None):
    """Load `src` into `core`, give it ownership of `own` pins, optionally preset GPRs."""
    chip = chip or P.Chip()
    chip.load_program(core, src)
    if own:
        chip.set_owner(own, core)
    for n, v in (regs or {}).items():
        chip.write_gpr(core, n, v)
    if enable:
        chip.enable(core)
    return chip


def run_halt(chip, core=0, max_cycles=20000, **kw):
    """Steps until `core` clears EN; returns number of steps taken."""
    return chip.run_until(lambda c: not c.cores[core].en, max_cycles, **kw)


def pin_trace(chip, n, pin=0, ui_in=None, uio_in=None):
    """Run n steps and return the uio_out/uo bit of physical pin `pin` after each step."""
    out = []
    for _ in range(n):
        uo, uio, oe = chip.run(1, ui_in, uio_in)
        v = (uio >> pin) & 1 if pin < 8 else (uo >> (pin - 8)) & 1
        out.append(v)
    return out
