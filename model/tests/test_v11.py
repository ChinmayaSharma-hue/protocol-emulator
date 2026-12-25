"""Behaviours pinned down by ARCHITECTURE.md change log v1.1 (RTL clarifications)."""
from conftest import P, make, run_halt


def host():
    b = P.Bench()
    return b, P.HostDriver(b)


def test_txf_drops_register_saturates_and_write_clears():
    b, h = host()
    h.push_tx(2, list(range(10)))
    assert h.read_core_reg(2, "TXF_DROPS") == 6
    chip = b.chip
    for _ in range(300):
        chip.push_tx(2, 0)
    assert h.read_core_reg(2, 0xC) == 255
    h.write_core_reg(2, 0xC, 0x1234)
    assert h.read_core_reg(2, 0xC) == 0
    assert h.read_core_reg(2, 0xD) == 0


def test_imem_readback_steals_one_tick_per_word():
    b, h = host()
    chip = b.chip
    h.load_program(0, "l: NOP\nJMP l")
    h.load_program(1, "l: NOP\nJMP l")
    h.write_reg(0x44, 0b11)
    ticks = {0: 0, 1: 0}
    chip.trace = lambda cyc, c, pc, ins, d: ticks.__setitem__(c, ticks[c] + 1) if c < 2 else None
    h.read_imem(0, 0, 5)
    # one steal per fetched word; the fetch at the end of each wL byte also prefetches the
    # next word, so a frame reading n words steals n + 1 ticks
    assert ticks[1] - ticks[0] == 6
    h.write_imem(1, 10, [0, 0, 0])               # writes do not steal
    assert ticks[1] - ticks[0] == 6


def test_restart_clears_osr_isr_codec_state():
    chip = make("l: JMP l")
    c = chip.cores[0]
    c.osr, c.isr, c.ocount, c.icount, c.run, c.nrzi_tx, c.nrzi_rx = 7, 9, 3, 4, 5, 0, 0
    c.crc, c.lr, c.txf = 0x55, 3, [1]
    chip.restart_core(0)
    assert (c.osr, c.isr, c.ocount, c.icount, c.run, c.nrzi_tx, c.nrzi_rx) == (0, 0, 0, 0, 0, 1, 1)
    assert (c.crc, c.lr, c.txf) == (0x55, 3, [1])


def test_reset_values():
    c = P.Chip().cores[0]
    assert (c.run, c.last, c.nrzi_tx, c.nrzi_rx, c.outmask) == (0, 1, 1, 1, 0xFFFF)


def test_mov_events_sets_and_clears_with_set_priority():
    chip = P.Chip()
    chip.events = 0x0F
    chip.load_program(0, "LDI r1, 0xF0\nMOV EVENTS, r1\nHALT")
    chip.load_program(1, "NOP\nEVCLR 4\nHALT")      # clear loses against core 0's set of bit 4
    chip.load_program(2, "NOP\nEVSET 0\nHALT")      # set wins against core 0's clear of bit 0
    chip.write_reg(0x44, 0b111)
    chip.run(2)
    assert chip.events == 0xF1


def test_stuff_counter_exact_compare_and_mode1_last_reset():
    # CAN mode right after reset: last=1, run=0 -> the first bit always starts a new run
    chip = make("MOV OSR, r1\nDRV 0\nl: OUTB 0\nJMP l", regs={1: 0x0F}, enable=False)
    chip.write_reg(0x05, P.shiftcfg(out_lsb=True, pull_thresh=4))
    chip.write_reg(0x09, P.codec(stuff_tx=True, stuff_identical=True, run=4))
    chip.enable(0)
    lv = []
    for _ in range(14):
        chip.run(1)
        lv.append(chip.outputs[1] & 1)
    # bits 1111 -> stuff 0 after 4; then ocount 0 -> zeros: 0 (stuff) counts as run 1 of 0s
    assert lv[2::2][:6] == [1, 1, 1, 1, 0, 0]
