"""Firmware build + load helpers shared by all fw/ drivers.

* ``build(path, **equ)`` -- preprocess and assemble a firmware source:
    - ``.include "file"`` (relative to the including file, or fw/lib/) is expanded textually,
    - every ``.equ NAME, value`` whose NAME is given in ``equ`` gets the new value
      (so one .s file is a template: pins, delays, polarity are assembly-time parameters),
    - unknown override names raise (typo protection).
  Returns a ``Firmware`` (imem words, cfg dict, labels, source text).
* ``clkdiv(ticks_per_second)`` -> (CLKDIV_INT, CLKDIV_FRAC, actual_rate) for the fractional
  divider (one tick = INT + FRAC/256 system clocks).
* ``load(host, core, fw, ...)`` -- stop the core, write IMEM + config + pin ownership + GPRs,
  RESTART (optionally enable).  Works with every host in fw/lib/host.py.
"""

import os
import re

from .host import (CTRL, CLKDIV_INT, CLKDIV_FRAC, PINBASE, CORE_REGS, GLOBAL_REGS, CLK_HZ,
                   GCTRL)

from pemu_asm import assemble  # noqa: E402  (path set up by .host)

LIB_DIR = os.path.dirname(os.path.abspath(__file__))
IMEM_DEPTH = 64

_EQU = re.compile(r"^(\s*\.equ\s+)([A-Za-z_.$][\w.$]*)(\s*,\s*)([^;]*?)(\s*(;.*)?)$", re.I)
_INC = re.compile(r'^\s*\.include\s+"([^"]+)"\s*(;.*)?$', re.I)


class Firmware(object):
    def __init__(self, res, text, name):
        self.imem = res["imem"]
        self.cfg = dict(res["cfg"])
        self.labels = res["labels"]
        self.text = text
        self.name = name

    @property
    def size(self):
        return len(self.imem)

    def label(self, name):
        return self.labels[name]

    def __repr__(self):
        return "<Firmware %s: %d/%d words>" % (self.name, self.size, IMEM_DEPTH)


def preprocess(path, equ=None, _seen=None):
    """Expand .include and apply .equ overrides. Returns source text."""
    equ = dict(equ or {})
    used = set()
    _seen = _seen or set()
    out = []

    def expand(p):
        p = os.path.abspath(p)
        if p in _seen:
            raise ValueError("recursive .include of %s" % p)
        _seen.add(p)
        with open(p) as f:
            for line in f.read().splitlines():
                m = _INC.match(line)
                if m:
                    inc = os.path.join(os.path.dirname(p), m.group(1))
                    if not os.path.exists(inc):
                        inc = os.path.join(LIB_DIR, m.group(1))
                    expand(inc)
                    continue
                m = _EQU.match(line)
                if m and m.group(2) in equ:
                    v = equ[m.group(2)]
                    used.add(m.group(2))
                    line = "%s%s%s%s%s" % (m.group(1), m.group(2), m.group(3), v, m.group(5))
                out.append(line)
        _seen.discard(p)

    expand(path)
    missing = set(equ) - used
    if missing:
        raise KeyError("no .equ for override(s) %s in %s" % (sorted(missing), path))
    return "\n".join(out) + "\n"


def build(path, **equ):
    text = preprocess(path, equ)
    return Firmware(assemble(text, IMEM_DEPTH), text, os.path.basename(path))


def clkdiv(tick_hz, clk_hz=CLK_HZ):
    """Fractional divider for a wanted tick rate. Raises if the rate is above clk_hz."""
    d = clk_hz / float(tick_hz)
    if d < 1.0 - 1e-9:
        raise ValueError("tick rate %.0f Hz above the %.0f Hz system clock" % (tick_hz, clk_hz))
    q = int(round(d * 256))
    i, f = q >> 8, q & 0xFF
    if i > 0xFFFF:
        raise ValueError("tick rate %.3f Hz too low for the 16-bit divider" % tick_hz)
    if i == 0:
        i, f = 1, 0
    return i, f, clk_hz / (i + f / 256.0)


async def load(host, core, fw, cfg=None, gprs=None, own=0, pinbase=0, div=(1, 0),
               start_pc=0, enable=False):
    """Stop `core`, load firmware `fw`, apply config (fw.cfg updated by `cfg`), give it the
    physical pins in `own`, preset GPRs {n: value}, RESTART at start_pc and optionally enable."""
    await host.write_core(core, CTRL, (start_pc & 0xFF) << 8)
    await host.write_imem(core, 0, fw.imem)
    c = dict(fw.cfg)
    c.update(cfg or {})
    own |= c.pop("OWN", 0)
    c.setdefault("PINBASE", pinbase)
    c["CLKDIV_INT"], c["CLKDIV_FRAC"] = div[0], div[1]
    for name, v in c.items():
        if name in CORE_REGS:
            await host.write_core(core, CORE_REGS[name], v)
        elif name in GLOBAL_REGS:
            await host.write_reg(GLOBAL_REGS[name], v)
        else:
            raise KeyError("unknown cfg register %r" % name)
    await host.set_owner(core, own)
    for n, v in (gprs or {}).items():
        await host.write_gpr(core, n, v)
    await host.write_core(core, CTRL, ((start_pc & 0xFF) << 8) | 2 | int(bool(enable)))


def pin_mask(*phys):
    """Ownership mask for output-capable physical pins (0..14); others are ignored."""
    m = 0
    for p in phys:
        if p is not None and 0 <= p < 15:
            m |= 1 << p
    return m


def shiftcfg(out_lsb=0, in_lsb=0, autopull=0, autopush=0, pull_thresh=0, push_thresh=0,
             open_drain=0, crc_auto=0):
    return ((out_lsb & 1) | (in_lsb & 1) << 1 | (autopull & 1) << 2 | (autopush & 1) << 3
            | (pull_thresh & 15) << 4 | (push_thresh & 15) << 8 | (open_drain & 1) << 12
            | (crc_auto & 1) << 13)


__all__ = ["Firmware", "build", "preprocess", "clkdiv", "load", "pin_mask", "shiftcfg",
           "PINBASE", "CLKDIV_INT", "CLKDIV_FRAC", "GCTRL"]
