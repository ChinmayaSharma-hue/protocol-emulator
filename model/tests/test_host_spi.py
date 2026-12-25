"""Front-door host SPI slave, decoded from pins exactly as the RTL must."""
import random

import pytest

from conftest import P, make, run_halt
from pemu_asm import assemble


def host(half=4):
    b = P.Bench()
    return b, P.HostDriver(b, half)


def test_id_and_caps():
    b, h = host()
    assert h.read_reg(0x45) == 0x5E10
    assert h.read_reg(0x47) == 0x104
    assert h.read_reg(0x48) == 0 and h.read_reg(0xFF) == 0 and h.read_reg(0x0C) == 0


@pytest.mark.parametrize("half", [4, 5, 9])
def test_write_read_all_config_regs(half):
    b, h = host(half)
    masks = {2: 0xFFFF, 3: 0x00FF, 4: 0x001F, 5: 0x3FFF, 6: 0xFFFF, 7: 0xFFFF, 8: 0x007F,
             9: 0x00FF, 0xA: 0x000F}
    rnd = random.Random(half)
    for core in range(4):
        for off, m in masks.items():
            v = rnd.randrange(65536)
            h.write_reg(core * 16 + off, v)
            assert h.read_reg(core * 16 + off) == v & m
    for addr, m in ((0x40, 0xFFFF), (0x41, 0x3FFF), (0x42, 0xFF), (0x43, 0xFF)):
        h.write_reg(addr, 0xFFFF)
        assert h.read_reg(addr) == m
    h.write_reg(0x45, 0)
    assert h.read_reg(0x45) == 0x5E10


def test_ctrl_readback():
    b, h = host()
    h.write_reg(0x10, 0x2A00 | 0x6)       # RESTART|STEP bits read back as 0
    assert h.read_reg(0x10) == 0x2A00
    assert b.chip.cores[1].pc == (0x2A & 63) + 1      # restart, then one stepped NOP


def test_imem_write_read_autoincrement():
    b, h = host()
    words = [0x1234, 0xABCD, 0x0F0F, 0xFFFF, 0]
    h.write_imem(2, 60, words)            # wraps 60..63, 0
    assert b.chip.cores[2].imem[60:64] == words[:4] and b.chip.cores[2].imem[0] == 0
    assert h.read_imem(2, 60, 5) == words
    assert b.chip.cores[1].imem[60] == 0


def test_push_pop_status():
    b, h = host()
    h.push_tx(1, [1, 2, 3, 4, 5, 6])
    assert b.chip.cores[1].txf == [1, 2, 3, 4] and b.chip.cores[1].tx_drops == 2
    assert h.status() == 0b0010_0000
    b.chip.cores[3].rxf = [0xBEEF, 0x1234]
    assert h.status() == 0b0010_1000
    assert h.pop_rx(3, 1) == [0xBEEF]
    assert b.chip.cores[3].rxf == [0x1234]          # no over-pop at end of frame
    assert h.pop_rx(3, 3) == [0x1234, 0, 0]
    assert b.chip.cores[3].rxf == []


def test_pop_commit_point():
    """The pop commits when the high byte (byte 3) completes; aborting after byte 2 keeps it."""
    b, h = host()
    b.chip.cores[0].rxf = [0xA1B2]
    h.xfer([0x06, 0, 0])
    assert b.chip.cores[0].rxf == [0xA1B2]
    h.xfer([0x06, 0, 0, 0])
    assert b.chip.cores[0].rxf == []


def test_pop_sees_word_pushed_during_frame():
    b, h = host()
    b.chip.load_program(0, "DELAY 300\nLDI r1, 77\nMOV RXF, r1\nHALT")
    b.chip.enable(0)
    got = h.pop_rx(0, 6)                   # word arrives mid-frame; exactly one copy, no loss
    assert got.count(77) == 1 and set(got) == {0, 77}
    assert b.chip.cores[0].rxf == []


def test_status_streams():
    b, h = host()
    b.chip.cores[0].rxf = [1]
    assert h.xfer([0x07, 0, 0, 0])[1:] == [1, 1, 1]


def test_miso_zero_when_cs_high_and_unknown_cmd_ignored():
    b, h = host()
    b.chip.cores[0].rxf = [0xFFFF]
    rec = []
    b.hooks.append(lambda bb: rec.append(bb.uo >> 7) if bb.cs_n else None)
    h.xfer([0x99, 0x01, 0x00, 0xFF, 0xFF])
    assert h.xfer([0x55, 0, 0]) == [0, 0, 0]
    h.pop_rx(0)
    b.tick(20)
    assert set(rec) == {0}
    assert b.chip.read_reg(0x01) & 0xFF == 0


def test_cs_abort_discards_partial_command():
    b, h = host()
    h.xfer([0x01, 0x05, 0x12])            # 3 of 4 bytes
    assert b.chip.read_reg(0x05) == 0
    h.write_reg(0x05, 0x0042)             # next command starts clean
    assert b.chip.read_reg(0x05) == 0x42


def test_partial_bits_then_cs_high():
    b, h = host()
    b.cs_n = 0
    b.tick(4)
    for _ in range(5):                    # 5 stray bits
        b.sck = 1
        b.tick(4)
        b.sck = 0
        b.tick(4)
    b.cs_n = 1
    b.tick(4)
    h.write_reg(0x02, 0x0007)
    assert b.chip.read_reg(0x02) == 7


def test_write_effective_cycle():
    """A config write lands at the edge where the 32nd SCK rise is *detected*
    (2 sync cycles + 1 edge-detect cycle after the pad rises)."""
    b, h = host()
    b.chip.load_program(0, "SET 0\nDRV 0\nl: JMP l")
    b.chip.set_owner(1, 0)
    rise_steps = []
    step = [0]

    def hook(bb):
        if bb.sck and not getattr(bb, "_ps", 0):
            rise_steps.append(step[0])
        bb._ps = bb.sck
        step[0] += 1
    b.hooks.append(hook)
    b.record = []
    h.write_reg(0x00, 1)
    last_rise = rise_steps[-1]
    first_high = next(i for i, r in enumerate(b.record) if r[1] & 1)
    # rise presented at step t -> detected (write applied) at t+2 -> core tick SET at t+3
    assert first_high == last_rise + 3


def test_read_capture_cycle_timestamp():
    """Register read data is captured when the dummy byte (byte 2) completes."""
    b, h = host()
    rise_steps, step = [], [0]

    def hook(bb):
        if bb.sck and not getattr(bb, "_ps", 0):
            rise_steps.append(step[0])
        bb._ps = bb.sck
        step[0] += 1
    b.hooks.append(hook)
    v = h.read_reg(0x46)
    t = rise_steps[23]                    # 24th rise = last bit of byte 2
    assert v == t + 2                     # timestamp value pre-edge at detection step t+2


def test_front_door_program_run_and_debug():
    b, h = host()
    src = """
        .cfg SHIFTCFG 0x0080        ; PULL_THRESH 8
    l:  MOV r1, TXF
        ADDI r1, 3
        MOV RXF, r1
        CMPI r1, 100
        JNZ l
        HALT
    """
    prog = h.load_program(1, src)
    assert h.read_imem(1, 0, len(prog["imem"])) == prog["imem"]
    assert h.read_core_reg(1, "SHIFTCFG") == 0x80
    h.write_core_reg(1, "CTRL", 1)
    h.push_tx(1, [10, 20, 97])
    b.tick(50)
    assert h.pop_rx(1, 3) == [13, 23, 100]
    st = h.read_core_reg(1, "STATUS")
    assert st & (1 << 12) and st & 0xFF == 6 and st & (1 << 8)
    for sel in range(15):
        assert h.dbg_read(1, sel) == b.chip.cores[1].dbg(sel)
    assert h.dbg_read(1, 1) == 100


def test_front_door_dbg_write_gpr():
    b, h = host()
    h.write_core_reg(2, "DBG_SEL", 5)
    h.write_core_reg(2, "DBG_DATA", 0xCAFE)
    assert b.chip.cores[2].r[5] == 0xCAFE


def test_front_door_step_and_restart():
    b, h = host()
    h.load_program(0, "LDI r1, 1\nLDI r1, 2\nLDI r1, 3\nHALT")
    h.write_core_reg(0, "CTRL", 4)
    assert b.chip.cores[0].r[1] == 1 and b.chip.cores[0].pc == 1
    h.write_core_reg(0, "CTRL", 4)
    assert b.chip.cores[0].r[1] == 2
    h.write_core_reg(0, "CTRL", 2 | (2 << 8))       # RESTART at START_PC 2
    assert b.chip.cores[0].pc == 2
    h.write_core_reg(0, "CTRL", 4 | (2 << 8))
    assert b.chip.cores[0].r[1] == 3


def test_gctrl_starts_cores_in_same_cycle():
    b, h = host()
    for k in range(4):
        h.load_program(k, "DRV %d\nSET %d\nl: JMP l" % (k, k))
    h.write_reg(0x40, 0b11100100)                    # pin k owned by core k
    b.record = []
    h.write_reg(0x44, 0xF)
    first = [next(i for i, r in enumerate(b.record) if (r[1] >> k) & 1) for k in range(4)]
    assert len(set(first)) == 1


def test_pins_sniffable_host_spi():
    b, h = host()
    h.load_program(0, "\n".join(["MOV r1, PINS"] * 64))
    h.write_core_reg(0, "PINBASE", 21)
    h.write_core_reg(0, "CTRL", 1)
    b.tick(5)                                         # CS high, SCK low, MOSI low
    assert b.chip.cores[0].r[1] & 7 == 0b100


def test_spi_random_regression_against_backdoor():
    """Random host transactions through the pins vs. the same ops applied by backdoor."""
    rnd = random.Random(1234)
    b, h = host()
    ref = P.Chip()
    for _ in range(60):
        op = rnd.randrange(4)
        core = rnd.randrange(4)
        if op == 0:
            addr = core * 16 + rnd.choice([2, 3, 4, 5, 6, 7, 8, 9])
            v = rnd.randrange(65536)
            h.write_reg(addr, v)
            ref.write_reg(addr, v)
        elif op == 1:
            a = rnd.randrange(64)
            ws = [rnd.randrange(65536) for _ in range(rnd.randrange(1, 4))]
            h.write_imem(core, a, ws)
            ref.load_imem(core, ws, a)
        elif op == 2:
            ws = [rnd.randrange(65536) for _ in range(rnd.randrange(1, 3))]
            h.push_tx(core, ws)
            for w in ws:
                ref.push_tx(core, w)
        else:
            addr = core * 16 + rnd.choice([2, 3, 4, 5, 8, 9, 10])
            assert h.read_reg(addr) == ref.read_reg(addr)
    for k in range(4):
        assert b.chip.cores[k].imem == ref.cores[k].imem
        assert b.chip.cores[k].txf == ref.cores[k].txf
        assert b.chip.cores[k].tx_drops == ref.cores[k].tx_drops


def test_rst_n():
    chip = make("SET 0\nDRV 0\nl: JMP l")
    chip.run(3)
    assert chip.outputs[1] & 1
    assert chip.step(0x80, 0, rst_n=0) == (0, 0, 0)
    assert chip.cores[0].en == 0 and chip.read_reg(0x46) == 0
    assert chip.cores[0].imem[0] != 0            # IMEM is not reset
