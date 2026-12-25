# SPDX-License-Identifier: Apache-2.0
"""PEMU shift-path unit tests: FIFOs, PULL/PUSH, autopull/autopush, bit order and
alignment, bit stuffing, NRZI, CRC, open-drain."""

import random

import cocotb
from cocotb.triggers import ClockCycles, FallingEdge

from pemu_host import *  # noqa: F401,F403
from pemu_isa import *   # noqa: F401,F403


async def setup(dut):
    host = PemuHost(dut)
    await host.init()
    return host


# ---------------------------------------------------------------- references
def word_bits(words, width=16, lsb_first=True):
    out = []
    for w in words:
        bits = [(w >> i) & 1 for i in range(width)]
        out += bits if lsb_first else bits[::-1]
    return out


def ref_line(data_bits, n_out, nrzi=False, stuff=False, mode=0, run_len=6):
    """Line bits produced by n_out OUTB instructions (spec §6.1)."""
    run, last, line, out, i = 0, 1, 1, [], 0
    while len(out) < n_out:
        if stuff and run == run_len:
            b = (1 - last) if mode else 0
            run, last = (1 if mode else 0), b
        else:
            if i >= len(data_bits):
                break
            b = data_bits[i]
            i += 1
            if stuff:
                if mode:
                    run = run + 1 if b == last else 1
                else:
                    run = run + 1 if b else 0
                last = b
        if nrzi:
            line = line if b else 1 - line
            out.append(line)
        else:
            out.append(b)
    return out


def line_bits_for(data_bits, n_data, stuff=False, mode=0, run_len=6):
    """Number of line bits needed to carry the first n_data data bits."""
    run, last, n_line, i = 0, 1, 0, 0
    while i < n_data:
        n_line += 1
        if stuff and run == run_len:
            b = (1 - last) if mode else 0
            run, last = (1 if mode else 0), b
            continue
        b = data_bits[i]
        i += 1
        if stuff:
            run = (run + 1 if b == last else 1) if mode else (run + 1 if b else 0)
            last = b
    return n_line


def crc_ref(data_bits, poly, width, reflect, init):
    mask = (1 << width) - 1
    crc = init & mask
    for b in data_bits:
        if reflect:
            fb = (crc & 1) ^ b
            crc >>= 1
        else:
            fb = ((crc >> (width - 1)) & 1) ^ b
            crc = (crc << 1) & mask
        if fb:
            crc ^= poly
    return crc & mask


def bits_of_words_msb(words):
    return word_bits(words, 16, lsb_first=False)


# ---------------------------------------------------------------- FIFO / PULL / PUSH
@cocotb.test()
async def test_fifo_host_paths(dut):
    """Host push/pop, levels, status byte, drop counter, pop-empty returns 0."""
    host = await setup(dut)
    await host.push(2, [0x1111, 0x2222, 0x3333, 0x4444, 0x5555, 0x6666])
    assert await host.rcore(2, TXF_DROPS) == 2
    assert (await host.status()) == 0x40                 # core 2 TX full
    assert await host.read_dbg(2, DBG_LEVELS) == 4
    # core 2: copy TXF -> RXF with +1
    prog = [MOVR(0, "TXF"), ADDI(0, 1), MOVW("RXF", 0), JMP(0)]
    await host.load(2, prog)
    await host.start(2)
    await ClockCycles(dut.clk, 50)
    assert (await host.status()) == 0x04                 # core 2 RX non-empty
    assert await host.read_dbg(2, DBG_LEVELS) == (4 << 4)
    assert await host.pop(2, 2) == [0x1112, 0x2223]
    assert await host.pop(2, 3) == [0x3334, 0x4445, 0x0000]   # third: FIFO empty
    assert await host.pop(2, 1) == [0x0000]
    await host.push(2, [0xFFFF])
    await ClockCycles(dut.clk, 20)
    assert await host.pop(2, 1) == [0x0000]              # wrapped +1
    st = await host.read_status(2)
    assert st["waiting"] == 1                            # blocked on empty TXF
    await host.wcore(2, TXF_DROPS, 0)
    assert await host.rcore(2, TXF_DROPS) == 0


@cocotb.test()
async def test_pull_push_nonblocking(dut):
    """PULL nb / PUSH nb set C on empty/full; blocking PULL aligns MSB-first data."""
    host = await setup(dut)
    prog = [
        PULL(block=False),        # 0: empty -> C=1
        MOVR(0, "FLAGS"),         # 1
        LDI(1, 0x0AB),            # 2
        MOVW("ISR", 1),           # 3
        PUSH(block=False),        # 4..7: 4 pushes ok
        PUSH(block=False),
        PUSH(block=False),
        PUSH(block=False),
        MOVW("ISR", 1),           # 8
        PUSH(block=False),        # 9: full -> C=1, ISR kept
        MOVR(2, "FLAGS"),         # 10
        MOVR(3, "ISR"),           # 11
        PULL(),                   # 12: blocking
        MOVR(4, "OSR"),           # 13
        MOVR(5, "COUNTS"),        # 14
        HALT(),
    ]
    await host.load(0, prog, cfg={SHIFTCFG: shiftcfg(out_lsb=0, pull_thresh=8)})
    await host.start(0)
    await ClockCycles(dut.clk, 40)
    st = await host.read_status(0)
    assert st["waiting"] == 1 and st["pc"] == 12
    await host.push(0, [0x00C3])
    await host.wait_halt(0)
    r = await host.read_gprs(0, range(6))
    assert r[0] & 2 and r[2] & 2
    assert r[3] == 0x0AB
    assert r[4] == 0xC300, hex(r[4])                     # left-aligned for MSB-first, thresh 8
    assert r[5] == (8 << 8)
    assert await host.pop(0, 4) == [0x0AB, 0, 0, 0]      # PUSH clears ISR


# ---------------------------------------------------------------- autopull / autopush loopback
async def run_loopback(host, dut, words, tx_cfg, rx_cfg, tx_codec=0, rx_codec=0,
                       n_tx=None, n_rx_words=4, n_rx=None):
    """Core 0 OUTB -> uo[0] (pin 8) -> core 1 INB, 4 ticks per bit.
    n_rx: number of INBs core 1 executes (None: forever)."""
    n_tx = n_tx or 200
    tx = [STUFFRST(), LDI(1, n_tx), OUTB(8, d=2), DJNZ(1, 2), HALT()]
    if n_rx is None:
        rx = [DELAY(5), INB(8, d=2), JMP(1)]
    else:
        rx = [DELAY(4), LDI(1, n_rx), INB(8, d=2), DJNZ(1, 2), HALT()]
    await host.load(0, tx, cfg={SHIFTCFG: tx_cfg, CODEC: tx_codec})
    await host.load(1, rx, cfg={SHIFTCFG: rx_cfg, CODEC: rx_codec})
    await host.push(0, words)
    await host.gctrl(set_mask=0b0011)
    for _ in range(100):
        await ClockCycles(dut.clk, 200)
        if (await host.read_dbg(1, DBG_LEVELS)) >> 4 >= n_rx_words:
            break
    await host.gctrl(clr_mask=0b0011)
    return await host.pop(1, n_rx_words)


@cocotb.test()
async def test_autopull_autopush_loopback(dut):
    """Autopull MSB-first 16 / autopush MSB-first 16 and LSB-first 8-bit variants."""
    host = await setup(dut)
    words = [0xA5C3, 0x1234, 0xFFFE, 0x8001]
    got = await run_loopback(host, dut, words,
                             shiftcfg(autopull=1), shiftcfg(autopush=1))
    assert got == words, [hex(w) for w in got]
    # LSB-first, 8-bit thresholds both sides: each word carries one byte
    words = [0x5A, 0x0F, 0xC1, 0x80]
    got = await run_loopback(host, dut, words,
                             shiftcfg(out_lsb=1, autopull=1, pull_thresh=8),
                             shiftcfg(in_lsb=1, autopush=1, push_thresh=8))
    assert got == words, [hex(w) for w in got]
    # MSB-first 5-bit frames (alignment for odd thresholds)
    words = [0x15, 0x0A, 0x1F, 0x01]
    got = await run_loopback(host, dut, words,
                             shiftcfg(autopull=1, pull_thresh=5),
                             shiftcfg(autopush=1, push_thresh=5))
    assert got == words, [hex(w) for w in got]


@cocotb.test()
async def test_stuff_nrzi_tx(dut):
    """TX bit stuffing (USB mode, CAN mode) and NRZI against a Python reference;
    core 1 captures the raw line."""
    host = await setup(dut)
    rnd = random.Random(7)
    cases = [
        dict(nrzi=True, stuff=True, mode=0, run_len=6),    # USB
        dict(nrzi=False, stuff=True, mode=1, run_len=5),   # CAN
        dict(nrzi=True, stuff=False, mode=0, run_len=6),   # NRZI only
        dict(nrzi=False, stuff=True, mode=0, run_len=3),
    ]
    for case in cases:
        words = [0xFFFF, rnd.choice([0x0000, 0xFFFF, 0x7E7E]), 0x0FF0, rnd.randrange(65536)]
        cv = codec(nrzi_tx=case["nrzi"], stuff_tx=case["stuff"], stuff_mode=case["mode"],
                   run=case["run_len"])
        exp = ref_line(word_bits(words), 64, **case)
        assert len(exp) == 64
        got = await run_loopback(host, dut, words, shiftcfg(out_lsb=1, autopull=1),
                                 shiftcfg(autopush=1), tx_codec=cv, n_tx=64)
        assert bits_of_words_msb(got) == exp, (case, [hex(w) for w in got])
        st = await host.read_status(0)
        assert st["s"] == int(case["stuff"])


@cocotb.test()
async def test_destuff_nrzi_rx(dut):
    """USB-style TX (NRZI+stuff) into RX (NRZI+destuff) recovers the data;
    S set, E clear; a stream without stuff bits sets E."""
    host = await setup(dut)
    for mode, run_len in [(0, 6), (1, 5)]:
        words = [0xFFFF, 0x00FF, 0xF00F, 0x7FFE]
        cv_tx = codec(nrzi_tx=1, stuff_tx=1, stuff_mode=mode, run=run_len)
        cv_rx = codec(nrzi_rx=1, stuff_rx=1, stuff_mode=mode, run=run_len)
        n_rx = line_bits_for(word_bits(words), 48, stuff=True, mode=mode, run_len=run_len)
        got = await run_loopback(host, dut, words, shiftcfg(out_lsb=1, autopull=1),
                                 shiftcfg(in_lsb=1, autopush=1), tx_codec=cv_tx,
                                 rx_codec=cv_rx, n_tx=120, n_rx_words=3, n_rx=n_rx)
        assert got == words[:3], (mode, [hex(w) for w in got])
        st = await host.read_status(1)
        assert st["s"] == 1 and st["e"] == 0, st
    # TX without stuffing: 16 ones in a row -> stuff error at RX
    words = [0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF]
    await run_loopback(host, dut, words, shiftcfg(out_lsb=1, autopull=1),
                       shiftcfg(in_lsb=1, autopush=1), tx_codec=codec(nrzi_tx=1),
                       rx_codec=codec(nrzi_rx=1, stuff_rx=1), n_tx=40, n_rx_words=1)
    st = await host.read_status(1)
    assert st["s"] == 1 and st["e"] == 1, st


# ---------------------------------------------------------------- CRC
async def run_crc(host, dut, data, width, poly, reflect, init_ones, lsb_first):
    prog = [CRCINIT(), LDI(1, 8 * len(data)), OUTB(9), DJNZ(1, 2), HALT()]
    await host.load(0, prog, cfg={
        SHIFTCFG: shiftcfg(out_lsb=lsb_first, autopull=1, pull_thresh=8, crc_auto=1),
        CRC_POLY_LO: poly & 0xFFFF, CRC_POLY_HI: poly >> 16,
        CRC_CFG: crccfg(width, reflect, init_ones)})
    await host.wcore(0, TXF_DROPS, 0)
    await host.push(0, list(data[:4]))
    await host.start(0)
    for b in data[4:]:
        await host.push(0, [b])
    await host.wait_halt(0)
    assert await host.rcore(0, TXF_DROPS) == 0
    lo = await host.read_dbg(0, DBG_CRC_LO)
    hi = await host.read_dbg(0, DBG_CRC_HI)
    return (hi << 16) | lo


@cocotb.test()
async def test_crc(dut):
    """CRC_AUTO on OUTB: CRC-16/USB, CRC-32, CRC-16/CCITT-FALSE (MSB-first),
    CRC-5/USB, plus CRCC from the C flag."""
    host = await setup(dut)
    msg = b"123456789"
    crc = await run_crc(host, dut, msg, 16, 0xA001, 1, 1, 1)
    assert crc ^ 0xFFFF == 0xB4C8, hex(crc)                       # CRC-16/USB check
    crc = await run_crc(host, dut, msg, 32, 0xEDB88320, 1, 1, 1)
    assert crc ^ 0xFFFFFFFF == 0xCBF43926, hex(crc)               # CRC-32 check
    crc = await run_crc(host, dut, msg, 16, 0x1021, 0, 1, 0)
    assert crc == 0x29B1, hex(crc)                                # CRC-16/CCITT-FALSE
    crc = await run_crc(host, dut, msg, 5, 0x14, 1, 1, 1)
    assert crc ^ 0x1F == 0x19, hex(crc)                           # CRC-5/USB check
    # CRCC: feed bits of r0 via BTST-free path: SHRI sets C = bit shifted out
    val = 0xB2
    prog = [CRCINIT(), LDI(0, val), LDI(1, 8),
            BIT("SHRI", 0, 1), CRCC(), DJNZ(1, 3), HALT()]
    await host.load(0, prog, cfg={CRC_POLY_LO: 0x8C, CRC_POLY_HI: 0,
                                  CRC_CFG: crccfg(8, 1, 0)})      # CRC-8/MAXIM poly reflected
    await host.start(0)
    await host.wait_halt(0)
    got = await host.read_dbg(0, DBG_CRC_LO)
    assert got == crc_ref(word_bits([val], 8, True), 0x8C, 8, True, 0), hex(got)


# ---------------------------------------------------------------- open drain
@cocotb.test()
async def test_open_drain(dut):
    """OPEN_DRAIN: OUTB drives out=0 and oe=~bit (1 = released)."""
    host = await setup(dut)
    prog = [DRV(3), LDI(1, 8), OUTB(3, d=2), DJNZ(1, 2), HALT()]
    await host.load(0, prog, cfg={SHIFTCFG: shiftcfg(autopull=1, pull_thresh=8, open_drain=1)})
    await host.push(0, [0x96])
    trace = []

    async def sampler():
        for _ in range(400):
            await FallingEdge(dut.clk)
            trace.append(((int(dut.uio_out.value) >> 3) & 1, (int(dut.uio_oe.value) >> 3) & 1))
    t = cocotb.start_soon(sampler())
    await host.start(0)
    await t
    assert all(o == 0 for o, _ in trace)
    oes = [oe for _, oe in trace]
    T = oes.index(1)                       # DRV visible
    bits = [1 - oes[T + 2 + 4 * i] for i in range(8)]
    assert bits == [(0x96 >> (7 - i)) & 1 for i in range(8)], oes[T:T + 40]
