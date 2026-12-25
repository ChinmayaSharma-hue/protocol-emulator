"""fw/lib build helpers: .include, .equ overrides, divider math, host adapters."""
import os

import pytest

from fw.lib.fwbuild import build, clkdiv, preprocess, pin_mask, shiftcfg
from fw.lib.host import run, ModelHost
from fw.lib.sim import model_bench

HERE = os.path.dirname(os.path.abspath(__file__))


def test_include_and_override(tmp_path):
    (tmp_path / "inc.s").write_text("        SET  PIN\n")
    (tmp_path / "main.s").write_text('        .equ PIN, 3   ; comment kept\n'
                                     '        .include "inc.s"\n        HALT\n')
    fw = build(str(tmp_path / "main.s"), PIN=9)
    assert fw.imem == [0x6000 | (1 << 9) | (9 << 4), 0x0100]
    assert "; comment kept" in fw.text
    with pytest.raises(KeyError):
        preprocess(str(tmp_path / "main.s"), {"PINN": 1})


def test_clkdiv():
    assert clkdiv(50e6) == (1, 0, 50e6)
    i, f, act = clkdiv(115200 * 16)
    assert (i, f) == (27, 32) and abs(act / (115200 * 16) - 1) < 1e-4
    with pytest.raises(ValueError):
        clkdiv(60e6)
    with pytest.raises(ValueError):
        clkdiv(10)


def test_helpers():
    assert pin_mask(0, 8, 16, None) == 0x101
    assert shiftcfg(out_lsb=1, autopull=1, pull_thresh=10) == 0xA5


def test_model_hosts_agree():
    """Backdoor and front-door model hosts give identical register / FIFO behaviour."""
    for spi in (False, True):
        host, board, bench = model_bench(spi=spi)
        run(host.write_core(1, 2, 0x1234))
        assert run(host.read_core(1, 2)) == 0x1234
        run(host.write_gpr(2, 5, 0xBEEF))
        assert run(host.read_dbg(2, 5)) == 0xBEEF
        run(host.push(0, [1, 2, 3]))
        assert run(host.levels(0)) == (3, 0)
        run(host.set_owner(3, 0b101))
        assert run(host.read_reg(0x40)) == (3 << 0) | (3 << 4)
