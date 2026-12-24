"""Random-program robustness: the model never crashes and its invariants always hold. The same
generator seeds the RTL-vs-model differential test (see model/README.md)."""
import random

import pytest

from conftest import P


def random_chip(rnd):
    chip = P.Chip()
    for k in range(4):
        chip.load_imem(k, [rnd.randrange(65536) for _ in range(64)])
        chip.write_reg(k * 16 + 2, rnd.choice([0, 1, 1, 2, 3]))
        chip.write_reg(k * 16 + 3, rnd.choice([0, 0, 64, 200]))
        chip.write_reg(k * 16 + 4, rnd.randrange(32))
        for off in (5, 6, 7, 8, 9):
            chip.write_reg(k * 16 + off, rnd.randrange(65536))
    chip.write_reg(0x40, rnd.randrange(65536))
    chip.write_reg(0x41, rnd.randrange(65536))
    chip.write_reg(0x42, rnd.randrange(256))
    chip.write_reg(0x44, 0xF)
    return chip


def check_invariants(chip):
    for c in chip.cores:
        assert 0 <= c.pc < P.IMEM_DEPTH
        assert len(c.txf) <= 4 and len(c.rxf) <= 4
        assert all(0 <= v < 65536 for v in c.r + c.txf + c.rxf + [c.osr, c.isr, c.outmask])
        assert 0 <= c.ocount <= 16 and 0 <= c.icount <= 16
        assert 0 <= c.crc < (1 << 32) and 0 <= c.lr < 256 and 0 <= c.tx_drops <= 255
        assert c.out >> 15 == 0 and c.oe >> 15 == 0
        assert all(b in (0, 1) for b in (c.z, c.c, c.s, c.e, c.en, c.waiting))
        assert 0 <= c.dly < 65536
    uo, uio, oe = chip.outputs
    assert 0 <= uo < 256 and 0 <= uio < 256 and 0 <= oe < 256
    assert 0 <= chip.events < 256


@pytest.mark.parametrize("seed", range(12))
def test_random_programs(seed):
    rnd = random.Random(seed)
    chip = random_chip(rnd)
    ui = uio = 0
    for _ in range(1500):
        if rnd.random() < 0.2:
            ui = rnd.randrange(32) | 0x80
            uio = rnd.randrange(256)
        r = rnd.random()
        if r < 0.03:
            chip.inject_host(push=(rnd.randrange(4), rnd.randrange(65536)))
        elif r < 0.06:
            chip.inject_host(pop=rnd.randrange(4))
        elif r < 0.07:
            chip.inject_host(reg_write=(0x44, rnd.randrange(16)))
        elif r < 0.075:
            chip.inject_host(reg_write=(rnd.randrange(4) * 16, rnd.randrange(65536)))
        chip.step(ui, uio)
        check_invariants(chip)
    assert len(chip.snapshot()["cores"]) == 4


def test_deterministic():
    outs = []
    for _ in range(2):
        rnd = random.Random(99)
        chip = random_chip(rnd)
        trace = [chip.step(rnd.randrange(256), rnd.randrange(256)) for _ in range(500)]
        outs.append((trace, [chip.debug_reads(k) for k in range(4)]))
    assert outs[0] == outs[1]
