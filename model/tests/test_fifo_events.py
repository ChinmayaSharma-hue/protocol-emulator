"""FIFOs, chain path, events (incl. EVWAITC arbitration), timestamp, same-cycle priorities."""
from conftest import P, make, run_halt


def test_fifo_depth_and_drops():
    chip = P.Chip()
    assert all(chip.push_tx(0, i) for i in range(4))
    assert not chip.push_tx(0, 99)
    assert chip.cores[0].tx_drops == 1
    assert chip.pop_rx(0) is None


def test_host_push_and_core_pop_same_cycle_full_fifo():
    chip = make("MOV r1, TXF\nHALT")
    for i in range(4):
        chip.push_tx(0, i + 1)
    chip.inject_host(push=(0, 77))      # full pre-edge -> dropped even though core pops
    chip.run(1)
    c = chip.cores[0]
    assert c.r[1] == 1 and c.txf == [2, 3, 4] and c.tx_drops == 1


def test_host_push_into_empty_not_bypassed():
    chip = make("MOV r1, TXF\nHALT")
    chip.inject_host(push=(0, 5))
    chip.run(1)
    c = chip.cores[0]
    assert c.waiting and c.txf == [5]
    chip.run(1)
    assert c.r[1] == 5


def test_host_pop_and_core_push_same_cycle():
    chip = make("LDI r1, 9\nMOV RXF, r1\nHALT")
    chip.cores[0].rxf = [1, 2, 3, 4]
    chip.run(1)
    chip.inject_host(pop=0)             # pre-edge full: core push stalls this cycle
    chip.run(1)
    assert chip.cores[0].rxf == [2, 3, 4] and chip.cores[0].waiting
    chip.run(1)
    assert chip.cores[0].rxf == [2, 3, 4, 9]


def test_host_pop_empty_does_not_take_same_cycle_push():
    chip = make("LDI r1, 9\nMOV RXF, r1\nHALT")
    chip.run(1)
    chip.inject_host(pop=0)
    chip.run(1)
    assert chip.cores[0].rxf == [9]


def test_chain_path_and_wrap():
    chip = P.Chip()
    for k in range(4):
        chip.load_program(k, "MOV r1, TXF\nADDI r1, 1\nMOV CHAIN, r1\nHALT")
    chip.push_tx(0, 100)
    chip.write_reg(0x44, 0xF)
    chip.run(40)
    assert [c.r[1] for c in chip.cores] == [101, 102, 103, 104]
    assert chip.cores[0].txf == [104]          # core 3 chains into core 0


def test_chain_stalls_when_full():
    chip = make("LDI r1, 7\nMOV CHAIN, r1\nHALT")
    chip.cores[1].txf = [1, 2, 3, 4]
    chip.run(5)
    assert chip.cores[0].pc == 1 and chip.cores[0].waiting
    chip.cores[1].txf.pop(0)
    run_halt(chip)
    assert chip.cores[1].txf == [2, 3, 4, 7]


def test_chain_loses_to_host_push_same_cycle():
    chip = make("LDI r1, 7\nMOV CHAIN, r1\nHALT")
    chip.run(1)
    chip.inject_host(push=(1, 55))
    chip.run(1)
    assert chip.cores[1].txf == [55] and chip.cores[0].waiting
    chip.run(1)
    assert chip.cores[1].txf == [55, 7] and not chip.cores[0].waiting


def test_events_set_clear_wait():
    chip = P.Chip()
    chip.load_program(0, "EVWAIT 3, 1\nLDI r1, 1\nEVWAIT 3, 0\nLDI r1, 2\nHALT")
    chip.load_program(1, "DELAY 5\nEVSET 3\nDELAY 5\nEVCLR 3\nHALT")
    chip.write_reg(0x44, 3)
    chip.run(8)                 # DELAY 5: steps 0..5, EVSET @6, EVWAIT done @7, LDI @8
    assert chip.cores[0].r[1] == 0 and chip.events == 8
    chip.run(1)
    assert chip.cores[0].r[1] == 1
    chip.run(20)
    assert chip.cores[0].r[1] == 2 and chip.events == 0


def test_evset_visible_next_cycle():
    chip = P.Chip()
    chip.load_program(0, "EVSET 0\nHALT")
    chip.load_program(1, "EVWAIT 0, 1\nHALT")
    trace = []
    chip.trace = lambda cyc, c, pc, ins, d: trace.append((cyc, c, pc, d))
    chip.write_reg(0x44, 3)
    chip.run(4)
    assert (0, 1, 0, False) in trace and (1, 1, 0, True) in trace


def test_evwaitc_lowest_core_wins():
    chip = P.Chip()
    chip.load_program(1, "EVWAITC 2\nHALT")
    chip.load_program(2, "EVWAITC 2\nHALT")
    chip.load_program(3, "EVWAIT 2, 1\nHALT")
    chip.write_reg(0x44, 0b1110)
    chip.run(3)
    chip.write_reg(0x43, 0b100)
    chip.run(1)
    assert chip.cores[1].pc == 1 and chip.cores[2].pc == 0 and chip.cores[3].pc == 1
    assert chip.events == 0
    chip.run(3)
    assert chip.cores[2].pc == 0 and chip.cores[2].waiting
    chip.write_reg(0x43, 0b100)
    chip.run(2)
    assert not chip.cores[2].en and chip.events == 0


def test_event_set_beats_clear_same_cycle():
    chip = P.Chip()
    chip.events = 0b10
    chip.load_program(0, "EVSET 1\nHALT")
    chip.load_program(1, "EVCLR 1\nHALT")
    chip.load_program(2, "EVWAITC 1\nHALT")
    chip.write_reg(0x44, 0b111)
    chip.run(1)
    assert chip.events == 0b10 and chip.cores[2].pc == 1


def test_events_spr_write_then_set_and_host_override():
    chip = P.Chip()
    chip.load_program(0, "LDI r1, 0xF0\nMOV EVENTS, r1\nMOV r2, EVENTS\nHALT")
    chip.load_program(1, "NOP\nEVSET 0\nHALT")
    chip.write_reg(0x44, 0b11)
    chip.run(2)
    assert chip.events == 0xF1
    chip.run(1)
    assert chip.cores[0].r[2] == 0xF1
    chip = P.Chip()
    chip.load_program(0, "EVSET 5\nHALT")
    chip.write_reg(0x44, 1)
    chip.inject_host(reg_write=(0x43, 0x01))
    chip.run(1)
    assert chip.events == 0x01


def test_timestamp():
    chip = make("MOV r1, TIMESTAMP\nNOP\nMOV r2, TIMESTAMP\nHALT")
    assert chip.read_reg(0x46) == 0
    run_halt(chip)
    assert chip.cores[0].r[1] == 0 and chip.cores[0].r[2] == 2
    assert chip.read_reg(0x46) == 4
    chip.timestamp = 0xFFFF
    chip.run(1)
    assert chip.read_reg(0x46) == 0


def test_status_byte():
    chip = P.Chip()
    chip.cores[1].rxf = [1]
    chip.cores[2].txf = [1, 2, 3, 4]
    chip.cores[3].rxf = [5]
    assert chip.host_status() == 0b0100_1010


def test_counts_and_levels_debug():
    chip = P.Chip()
    c = chip.cores[0]
    c.txf = [1, 2, 3]
    c.rxf = [1]
    c.ocount, c.icount = 16, 5
    assert chip.debug_reads(0)[1 + 13] == (16 << 8) | 5
    assert chip.debug_reads(0)[1 + 14] == 0x13
    chip.write_reg(0x0A, 14)
    assert chip.read_reg(0x0B) == 0x13
    chip.write_reg(0x0A, 3)
    chip.write_reg(0x0B, 0xABCD)
    assert c.r[3] == 0xABCD
    chip.write_reg(0x0A, 9)
    chip.write_reg(0x0B, 0x1111)                 # DBG_SEL >= 8: write ignored
    assert c.isr == 0
    chip.write_reg(0x0A, 15)
    assert chip.read_reg(0x0B) == 0


def test_host_gpr_write_beats_core_write():
    chip = make("l: LDI r3, 1\nJMP l")
    chip.write_reg(0x0A, 3)
    chip.inject_host(reg_write=(0x0B, 0x4444))
    chip.run(1)
    assert chip.cores[0].r[3] == 0x4444


def test_host_pinbase_write_beats_core():
    chip = make("LDI r1, 9\nMOV PINBASE, r1\nHALT")
    chip.run(1)
    chip.inject_host(reg_write=(0x04, 3))
    chip.run(1)
    assert chip.cores[0].pinbase == 3
