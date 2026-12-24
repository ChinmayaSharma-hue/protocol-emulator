"""OSR/ISR alignment, thresholds, autopull/autopush and stalls, NRZI, bit stuffing, CRC_AUTO."""
import pytest

from conftest import P, make, run_halt, pin_trace

sc = P.shiftcfg
cd = P.codec


def outb_bits(chip, n, pin=0):
    """Run until n OUTB completions on core 0 and return the pin level after each."""
    bits = []
    done = []
    chip.trace = lambda cyc, c, pc, ins, d: done.append(d and (ins >> 9) == 0x35)
    for _ in range(10000):
        done.clear()
        uo, uio, oe = chip.run(1)
        if any(done):
            bits.append((uio >> pin) & 1)
            if len(bits) == n:
                break
    chip.trace = None
    return bits


def setup(src, shift=0, codec_=0, regs=None):
    chip = make(src, regs=regs, enable=False)
    chip.write_reg(0x05, shift)
    chip.write_reg(0x09, codec_)
    return chip


LOOP_OUT = "DRV 0\nl: OUTB 0\nJMP l"


def test_outb_msb_first_16():
    chip = setup("MOV OSR, r1\n" + LOOP_OUT, sc(), regs={1: 0xA5C3})
    chip.enable(0)
    bits = outb_bits(chip, 18)
    assert bits[:16] == [int(b) for b in "1010010111000011"]
    assert bits[16:] == [0, 0]            # ocount 0, no autopull -> zeros
    assert chip.cores[0].ocount == 0


def test_outb_lsb_first_16():
    chip = setup("MOV OSR, r1\n" + LOOP_OUT, sc(out_lsb=True), regs={1: 0xA5C3})
    chip.enable(0)
    assert outb_bits(chip, 16) == [int(b) for b in reversed("1010010111000011")]


def test_osr_alignment_thresh8():
    chip = setup("MOV OSR, r1\nMOV r2, OSR\nMOV r3, COUNTS\nHALT", sc(pull_thresh=8),
                 regs={1: 0x00A5})
    chip.enable(0)
    run_halt(chip)
    c = chip.cores[0]
    assert c.r[2] == 0xA500 and c.r[3] == 8 << 8
    chip = setup("MOV OSR, r1\nMOV r2, OSR\nHALT", sc(pull_thresh=8, out_lsb=True),
                 regs={1: 0x12A5})
    chip.enable(0)
    run_halt(chip)
    assert chip.cores[0].r[2] == 0x12A5            # LSB-first: not masked


def test_outb_thresh8_msb_then_zeros():
    chip = setup("MOV OSR, r1\n" + LOOP_OUT, sc(pull_thresh=8), regs={1: 0x1281})
    chip.enable(0)
    assert outb_bits(chip, 10) == [1, 0, 0, 0, 0, 0, 0, 1, 0, 0]


def test_outb_lsb_after_ocount_zero_forces_zero():
    # LSB-first, thresh 4, upper bits of the loaded word are not masked but never escape
    chip = setup("MOV OSR, r1\n" + LOOP_OUT, sc(pull_thresh=4, out_lsb=True), regs={1: 0xFFF5})
    chip.enable(0)
    assert outb_bits(chip, 6) == [1, 0, 1, 0, 0, 0]


def test_pull_blocking_and_counts():
    chip = setup("PULL\nMOV r1, OSR\nMOV r2, COUNTS\nHALT", sc(pull_thresh=5))
    chip.enable(0)
    chip.run(5)
    assert chip.cores[0].pc == 0 and chip.cores[0].waiting
    chip.push_tx(0, 0x13)
    run_halt(chip)
    c = chip.cores[0]
    assert c.r[1] == (0x13 << 11) & 0xFFFF and c.r[2] == 5 << 8


def test_pull_nonblocking():
    chip = setup("PULL nb\nMOV r1, FLAGS\nPULL nb\nMOV r2, FLAGS\nMOV r3, OSR\nHALT",
                 sc(out_lsb=True))
    chip.enable(0)
    chip.run(2)
    chip.push_tx(0, 0xBEEF)
    run_halt(chip)
    c = chip.cores[0]
    assert c.r[1] & 2 == 2 and c.r[2] & 2 == 0 and c.r[3] == 0xBEEF


def test_autopull_and_stall_not_counted_as_delay():
    chip = setup("DRV 0\nl: OUTB 0 [1]\nJMP l", sc(autopull=True, pull_thresh=2, out_lsb=True))
    chip.enable(0)
    # empty TXF: OUTB stalls; then push 0b01 -> bits 1,0 each 2 ticks + JMP
    trace = []
    chip.trace = lambda cyc, c, pc, ins, d: trace.append((cyc, pc, d))
    chip.run(4)
    assert [t[2] for t in trace[1:]] == [False, False, False]
    chip.push_tx(0, 0b01)
    chip.push_tx(0, 0b10)
    levels = pin_trace(chip, 12)
    # OUTB completes at step 4 (pin=1), delay 5, JMP 6, OUTB@7 pin=0, delay 8, JMP 9,
    # OUTB@10 -> autopull word 2 bit0 = 0, delay 11...
    assert levels[:10] == [1, 1, 1, 0, 0, 0, 0, 0, 0, 1]
    assert chip.cores[0].txf == []


def test_autopull_pops_and_emits_same_tick():
    chip = setup("DRV 0\nOUTB 0\nMOV r1, COUNTS\nHALT", sc(autopull=True, pull_thresh=3))
    chip.push_tx(0, 0b100)
    chip.enable(0)
    run_halt(chip)
    c = chip.cores[0]
    assert c.r[1] == 2 << 8 and chip.outputs[1] & 1 == 1 and c.txf == []


def test_inb_msb_and_lsb():
    for lsb, expect in ((False, 0b1011), (True, 0b1101)):
        chip = setup("INB 16\nINB 17\nINB 16\nINB 16\nMOV r1, ISR\nMOV r2, COUNTS\nHALT",
                     sc(in_lsb=lsb))
        chip.run(3, ui_in=0x81)
        chip.enable(0)
        run_halt(chip)
        assert chip.cores[0].r[1] == expect and chip.cores[0].r[2] == 4


def test_inb_saturates_at_16():
    chip = setup("l: INB 16\nJMP l", sc())
    chip.run(3, ui_in=0x81)
    chip.enable(0)
    chip.run(2 * 20)
    c = chip.cores[0]
    assert c.icount == 16 and c.isr == 0xFFFF


def test_push_blocking_nb_and_isr_clear():
    chip = setup("LDI r1, 0x55\nMOV ISR, r1\nPUSH\nMOV r2, ISR\nPUSH nb\nPUSH nb\nPUSH nb\n"
                 "MOV r3, FLAGS\nPUSH nb\nMOV r4, FLAGS\nPUSH\nHALT", sc())
    chip.enable(0)
    chip.run(20)
    c = chip.cores[0]
    assert c.rxf == [0x55, 0, 0, 0]
    assert c.r[2] == 0 and c.r[3] & 2 == 0 and c.r[4] & 2 == 2
    assert c.pc == 10 and c.waiting
    assert chip.pop_rx(0) == 0x55
    run_halt(chip)
    assert len(c.rxf) == 4


def test_autopush_threshold_and_stall_without_sampling():
    chip = setup("l: INB 16\nJMP l", sc(autopush=True, push_thresh=4, in_lsb=True))
    chip.cores[0].rxf = [1, 2, 3, 4]
    chip.run(3, ui_in=0x81)
    chip.enable(0)
    chip.run(6)                       # INB,JMP,INB,JMP,INB,JMP -> icount 3
    c = chip.cores[0]
    assert c.icount == 3
    chip.run(10, ui_in=0x80)          # 4th INB stalls (RXF full): nothing sampled
    assert c.icount == 3 and c.waiting and c.isr == 0b111
    chip.pop_rx(0)
    chip.run(1)
    assert c.rxf[-1] == 0b0111 and c.icount == 0 and c.isr == 0


def test_mov_txf_rxf_blocking():
    chip = setup("MOV r1, TXF\nADDI r1, 1\nMOV RXF, r1\nHALT", sc())
    chip.cores[0].rxf = [9, 9, 9, 9]
    chip.enable(0)
    chip.run(3)
    assert chip.cores[0].pc == 0
    chip.push_tx(0, 41)
    chip.run(5)
    assert chip.cores[0].pc == 2 and chip.cores[0].waiting
    chip.pop_rx(0)
    run_halt(chip)
    assert chip.cores[0].rxf == [9, 9, 9, 42]


def test_mov_isr_osr_spr_semantics():
    chip = setup("LDI r1, 0x1F\nMOV ISR, r1\nINB 16\nMOV r2, ISR\nMOV r3, COUNTS\nHALT", sc())
    chip.run(3, ui_in=0x81)
    chip.enable(0)
    run_halt(chip)
    assert chip.cores[0].r[2] == 0x3F and chip.cores[0].r[3] == 1


# --------------------------------------------------------------------------- NRZI
def test_nrzi_tx():
    chip = setup("STUFFRST\nMOV OSR, r1\n" + LOOP_OUT, sc(out_lsb=True, pull_thresh=8),
                 cd(nrzi_tx=True), regs={1: 0b10110010})
    chip.enable(0)
    # data LSB first: 0 1 0 0 1 1 0 1 ; line starts at J=1, 0 toggles
    assert outb_bits(chip, 8) == [0, 0, 1, 0, 0, 0, 1, 1]


def test_nrzi_rx():
    chip = _rx_chip(cd(nrzi_rx=True), sc(in_lsb=True, push_thresh=8, autopush=True))
    _rx_feed(chip, [0, 0, 1, 0, 0, 0, 1, 1])
    chip.run(1)
    assert chip.pop_rx(0) == 0b10110010


def test_nrzi_levels_untouched_when_disabled():
    chip = setup("MOV OSR, r1\nOUTB 0\nOUTB 0\nINB 16\nHALT", sc(out_lsb=True), regs={1: 0b01})
    chip.enable(0)
    run_halt(chip)
    assert chip.cores[0].nrzi_tx == 1 and chip.cores[0].nrzi_rx == 1


# --------------------------------------------------------------------------- stuffing
def test_stuff_tx_usb():
    chip = setup("STUFFRST\nMOV OSR, r1\n" + LOOP_OUT, sc(out_lsb=True, pull_thresh=8),
                 cd(stuff_tx=True, run=6), regs={1: 0xFF})
    chip.enable(0)
    bits = outb_bits(chip, 10)
    assert bits == [1, 1, 1, 1, 1, 1, 0, 1, 1, 0]
    c = chip.cores[0]
    assert c.s == 1 and c.ocount == 0


def test_stuff_tx_usb_with_nrzi():
    chip = setup("STUFFRST\nMOV OSR, r1\n" + LOOP_OUT, sc(out_lsb=True, pull_thresh=8),
                 cd(stuff_tx=True, nrzi_tx=True, run=6), regs={1: 0xFF})
    chip.enable(0)
    assert outb_bits(chip, 9) == [1, 1, 1, 1, 1, 1, 0, 0, 0]


def test_stuff_tx_can_mode():
    # 5 zeros, then 4 ones: stuff 1 after zeros, and the stuff bit starts the next run
    word = 0b1111 << 5
    chip = setup("STUFFRST\nMOV OSR, r1\n" + LOOP_OUT, sc(out_lsb=True, pull_thresh=10),
                 cd(stuff_tx=True, stuff_identical=True, run=5), regs={1: word | (1 << 9)})
    chip.enable(0)
    bits = outb_bits(chip, 12)
    assert bits == [0, 0, 0, 0, 0, 1, 1, 1, 1, 1, 0, 1]


def test_stuff_tx_s_flag_and_jmp_s():
    chip = setup("STUFFRST\nMOV OSR, r1\nl: OUTB 15\nJS done\nJMP l\ndone: MOV r2, COUNTS\nHALT",
                 sc(out_lsb=True), cd(stuff_tx=True, run=3), regs={1: 0x7})
    chip.enable(0)
    run_halt(chip)
    c = chip.cores[0]
    assert c.s == 0 and c.r[2] == (13 << 8)      # 3 data bits consumed, then stuff


def _rx_feed(chip, line, period=2):
    """Bit j is presented during relative steps 2j, 2j+1 and sampled by the INB at 2j+2."""
    for b in line:
        chip.run(period, ui_in=0x80 | b)


def _rx_chip(codec_, shift=None):
    chip = setup("STUFFRST\nNOP\nl: INB 16\nJMP l",
                 shift if shift is not None else sc(in_lsb=True), codec_)
    chip.run(3, ui_in=0x80)
    chip.enable(0)
    return chip


def test_destuff_rx_usb_ok_and_error():
    chip = _rx_chip(cd(stuff_rx=True, run=6))
    _rx_feed(chip, [1, 1, 1, 1, 1, 1, 0, 1, 0])
    chip.run(1)
    c = chip.cores[0]
    assert c.s == 1 and c.e == 0
    assert c.isr == 0b01111111 and c.icount == 8
    chip = _rx_chip(cd(stuff_rx=True, run=6))
    _rx_feed(chip, [1, 1, 1, 1, 1, 1, 1])        # 7th one is a stuff error
    chip.run(1)
    c = chip.cores[0]
    assert c.s == 1 and c.e == 1 and c.isr == 0x3F and c.icount == 6


def test_destuff_rx_can_mode():
    chip = _rx_chip(cd(stuff_rx=True, stuff_identical=True, run=5))
    line = [0, 0, 0, 0, 0, 1, 1, 1, 1, 1, 0, 1]
    _rx_feed(chip, line)
    chip.run(1)
    c = chip.cores[0]
    assert c.e == 0 and c.s == 1
    assert c.isr == 0x3E0 and c.icount == 10


def test_jmp_e_clears():
    chip = _rx_chip(cd(stuff_rx=True, run=2))
    _rx_feed(chip, [1, 1, 1])
    chip.run(1)
    assert chip.cores[0].e == 1 and chip.cores[0].icount == 2


# --------------------------------------------------------------------------- CRC engine on-chip
def test_crcinit_and_spr():
    chip = setup("CRCINIT\nMOV r1, CRC_LO\nMOV r2, CRC_HI\nLDI r3, 0x12\nMOV CRC_HI, r3\n"
                 "MOV r4, CRC_HI\nHALT", 0)
    chip.write_reg(0x08, P.crc_cfg(20, init_ones=True))
    chip.enable(0)
    run_halt(chip)
    c = chip.cores[0]
    assert (c.r[1], c.r[2], c.r[4]) == (0xFFFF, 0x000F, 0x12)
    assert chip.read_reg(0x08) == 19 | 64


def test_crc_auto_outb_vs_engine():
    chip = setup("CRCINIT\nMOV OSR, r1\nl: OUTB 15\nJOCZ d\nJMP l\nd: HALT",
                 sc(crc_auto=True), regs={1: 0xC0DE})
    chip.write_reg(0x06, 0x8005)
    chip.write_reg(0x08, P.crc_cfg(16))
    chip.enable(0)
    run_halt(chip)
    crc = 0
    for i in range(15, -1, -1):
        crc = P.crc_feed(crc, (0xC0DE >> i) & 1, 0x8005, 16, False)
    assert chip.cores[0].crc == crc


def test_crc_auto_ignores_stuff_bits():
    chip = setup("CRCINIT\nSTUFFRST\nMOV OSR, r1\nl: OUTB 15\nJOCZ d\nJMP l\nd: HALT",
                 sc(crc_auto=True, out_lsb=True), cd(stuff_tx=True, run=1), regs={1: 0xFFFF})
    chip.write_reg(0x06, 0xA001)
    chip.write_reg(0x08, P.crc_cfg(16, reflect=True, init_ones=True))
    chip.enable(0)
    run_halt(chip)
    crc = 0xFFFF
    for i in range(16):
        crc = P.crc_feed(crc, 1, 0xA001, 16, True)
    assert chip.cores[0].crc == crc
