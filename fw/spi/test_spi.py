"""SPI master + SPI slave firmware on the golden model against the SPI BFMs."""
import random

import pytest

from fw.lib.host import run
from fw.lib.sim import model_bench, run_until
from fw.spi.spi import SpiMaster, SpiSlave, TICKS_PER_BIT
from models.spi_bfm import SpiDevice, SpiMasterBfm

CLK = 50_000_000
MOSI, SCK, CS, MISO = 0, 1, 2, 3


def master_env(mode=0, bits=8, lsb=False, sck_hz="max", responses=None, tco=1, spi=False,
               fill=0):
    host, board, bench = model_bench(pullup=1 << CS, spi=spi)
    dev = board.add(SpiDevice(sck=SCK, mosi=MOSI, miso=MISO, cs=CS, mode=mode, bits=bits,
                              lsb_first=lsb, responses=responses, tco=tco))
    m = SpiMaster(host, 0, mosi=MOSI, sck=SCK, cs=CS, miso=MISO, mode=mode, bits=bits,
                  lsb_first=lsb, sck_hz=sck_hz, fill=fill)
    run(m.setup())
    bench.tick(20)
    return m, dev, host, board


@pytest.mark.parametrize("seed", range(16))
def test_master_random_full_duplex(seed):
    rng = random.Random(seed)
    mode = rng.randrange(4)
    bits = rng.choice([8, 16, rng.randint(1, 16)])
    lsb = rng.random() < 0.5
    sck = rng.choice(["max", 4e6, 1e6, rng.uniform(0.3e6, 7.1e6)])
    n = rng.randint(1, 12)
    mask = (1 << bits) - 1
    tx = [rng.randrange(1 << bits) for _ in range(n)]
    resp = [rng.randrange(1 << bits) for _ in range(n)]
    m, dev, host, board = master_env(mode, bits, lsb, sck, responses=list(resp))
    got = run(m.transfer(tx))
    run(m.idle())
    assert dev.frames == [tx], (mode, bits, lsb, sck)
    assert got == [w & mask for w in resp]
    assert board.contention == 0 and dev.misaligned == 0


@pytest.mark.parametrize("mode", range(4))
def test_master_sck_waveform(mode):
    """SCK idles at CPOL, has exactly 8 cycles per byte, 3 clocks high, f_clk/6 (CPHA0)
    or f_clk/7 (CPHA1)."""
    m, dev, host, board = master_env(mode, 8, sck_hz="max", responses=[0])
    host.bench.record = []
    run(m.transfer([0xA5]))
    run(m.idle())
    sck = [(r[1] >> SCK) & 1 for r in host.bench.record]
    cs = [(r[1] >> CS) & 1 for r in host.bench.record]
    cpol = mode >> 1
    assert sck[0] == cpol and sck[-1] == cpol
    lead = [i for i in range(1, len(sck)) if sck[i] != sck[i - 1] and sck[i] != cpol]
    trail = [i for i in range(1, len(sck)) if sck[i] != sck[i - 1] and sck[i] == cpol]
    assert len(lead) == len(trail) == 8
    assert all(b - a == 6 + (mode & 1) for a, b in zip(lead, lead[1:]))
    assert all(t - l == 3 for l, t in zip(lead, trail))
    lo = cs.index(0)
    hi = len(cs) - 1 - cs[::-1].index(0)
    assert lo < lead[0] - 2 and hi > trail[-1]


def test_master_cs_hold_and_read_write_helpers():
    """Flash-style: write cmd with CS held, read with fill, release; then a write-only."""
    mem = [0x10, 0x20, 0x30, 0x40]
    seen = []

    def responder(frame):
        seen.append(list(frame))
        k = len(frame) - 4
        return mem[k] if 0 <= k < len(mem) else 0xEE

    m, dev, host, board = master_env(0, 8, responses=responder, fill=0xFF)
    assert run(m.transfer([0x03, 0x00, 0x00, 0x00], hold=True)) == [0xEE] * 4
    assert run(m.read(4, hold=True)) == mem
    run(m.cs_release())
    run(m.write([0x06, 0x07]))
    run(m.idle())
    assert dev.frames == [[0x03, 0, 0, 0, 0xFF, 0xFF, 0xFF, 0xFF], [0x06, 0x07]]
    assert run(host.recv_avail(0)) == []              # write() leaves nothing to pop


def test_master_cs_assert_release_only():
    m, dev, host, board = master_env(0, 8)
    run(m.cs_assert())
    run(m.idle())
    assert (host.bench.uio_out >> CS) & 1 == 0
    run(m.cs_release())
    run(m.idle())
    assert (host.bench.uio_out >> CS) & 1 == 1
    assert dev.frames == [[]]


def test_master_long_transfer_flow_control():
    rng = random.Random(5)
    tx = [rng.randrange(65536) for _ in range(40)]
    resp = [rng.randrange(65536) for _ in range(40)]
    m, dev, host, board = master_env(3, 16, False, 2e6, responses=list(resp))
    assert run(m.transfer(tx)) == resp
    assert dev.frames == [tx]


@pytest.mark.parametrize("tco", [1, 2])
def test_master_max_sck_with_slow_device(tco):
    """At f_clk/6 MISO may change up to 2 clocks after the launching edge."""
    rng = random.Random(tco)
    for mode in range(4):
        resp = [rng.randrange(256) for _ in range(6)]
        m, dev, host, board = master_env(mode, 8, sck_hz="max", responses=list(resp),
                                         tco=tco)
        assert run(m.transfer([1, 2, 3, 4, 5, 6])) == resp, mode


def test_master_front_door():
    m, dev, host, board = master_env(1, 8, responses=[0x5A, 0xC3], spi=True, sck_hz=2e6)
    assert run(m.transfer([0x11, 0x22])) == [0x5A, 0xC3]
    assert dev.frames == [[0x11, 0x22]]


def test_master_sizes():
    host, _, _ = model_bench()
    assert SpiMaster(host).fw.size <= 64 and TICKS_PER_BIT == 6


# ----------------------------------------------------------------------------- slave
def slave_env(mode=0, bits=8, lsb=False, half=8, fill=0xFF, spi=False):
    host, board, bench = model_bench(pullup=(1 << 18), spi=spi)
    mb = board.add(SpiMasterBfm(sck=16, mosi=17, miso=0, cs=18, mode=mode, bits=bits,
                                lsb_first=lsb, half=half))
    s = SpiSlave(host, 0, sck=16, mosi=17, cs=18, miso=0, mode=mode, bits=bits,
                 lsb_first=lsb, fill=fill)
    return s, mb, host, board, bench


def finish(host, mb, limit=200000):
    run_until(host, lambda: not mb.busy, limit)


@pytest.mark.parametrize("seed", range(12))
def test_slave_random(seed):
    rng = random.Random(1000 + seed)
    mode = rng.randrange(4)
    bits = rng.choice([8, 16, rng.randint(2, 16)])
    lsb = rng.random() < 0.5
    half = rng.randint(7, 40)
    mask = (1 << bits) - 1
    s, mb, host, board, bench = slave_env(mode, bits, lsb, half)
    resp = [rng.randrange(1 << bits) for _ in range(3)]
    run(s.respond(resp))
    run(s.setup())
    bench.tick(40)
    tx = [rng.randrange(1 << bits) for _ in range(3)]
    mb.transfer(tx)
    finish(host, mb)
    assert mb.results == [resp], (mode, bits, lsb, half)
    assert run(s.received(3)) == tx
    tx2 = [rng.randrange(1 << bits) for _ in range(2)]
    mb.transfer(tx2)                                  # nothing queued: fill pattern
    finish(host, mb)
    assert mb.results[1] == [0xFF & mask] * 2
    assert run(s.received(2)) == tx2
    assert board.contention == 0


@pytest.mark.parametrize("mode", range(4))
def test_slave_miso_released_when_deselected(mode):
    s, mb, host, board, bench = slave_env(mode)
    run(s.setup())
    bench.tick(40)
    assert (host.bench.uio_oe & 1) == 0
    mb.transfer([0x12, 0x34])
    for _ in range(200):
        bench.tick(1)
        if mb.lv["cs"] == 0 and mb.busy:
            break
    bench.tick(20)
    assert (host.bench.uio_oe & 1) == 1
    finish(host, mb)
    bench.tick(600)                                    # > r6 timeout ticks
    assert (host.bench.uio_oe & 1) == 0


@pytest.mark.parametrize("mode", range(4))
def test_slave_streaming_many_words_host_refills(mode):
    """A 24-byte transaction with the host feeding the TX FIFO concurrently."""
    s, mb, host, board, bench = slave_env(mode, half=40)
    data = list(range(0x40, 0x58))
    run(s.respond(data[:4]))
    run(s.setup())
    bench.tick(40)
    mb.transfer(list(range(24)))
    q = data[4:]
    rx = []
    while mb.busy:
        tx, rxl = run(host.levels(0))
        if q and tx < 4:
            run(host.push(0, q[:4 - tx]))
            q = q[4 - tx:]
        rx += run(s.received_avail())
        bench.tick(50)
    rx += run(s.received_avail())
    assert mb.results == [data]
    assert rx == list(range(24))


def test_slave_max_sck():
    """Verified limit: half period 6 clocks (4.17 MHz at 50 MHz); 5 clocks fails."""
    for mode in range(4):
        s, mb, host, board, bench = slave_env(mode, half=6)
        run(s.respond([0x9C, 0x3A, 0x55, 0xF0]))
        run(s.setup())
        bench.tick(40)
        mb.transfer([1, 2, 3, 4])
        finish(host, mb)
        assert mb.results == [[0x9C, 0x3A, 0x55, 0xF0]], mode
    s, mb, host, board, bench = slave_env(0, half=5)
    run(s.respond([0x9C, 0x3A]))
    run(s.setup())
    bench.tick(40)
    mb.transfer([1, 2])
    finish(host, mb)
    assert mb.results != [[0x9C, 0x3A]]


def test_slave_rx_overflow_drops_but_stays_aligned():
    s, mb, host, board, bench = slave_env(0)
    run(s.setup())
    bench.tick(40)
    mb.transfer(list(range(1, 9)))                     # 8 words, nobody pops
    finish(host, mb)
    assert run(s.received(4)) == [1, 2, 3, 4]
    mb.transfer([0xA0, 0xA1])
    finish(host, mb)
    assert run(s.received(2)) == [0xA0, 0xA1]


def test_slave_front_door():
    s, mb, host, board, bench = slave_env(3, spi=True, half=10)
    run(s.respond([0xDE, 0xAD]))
    run(s.setup())
    bench.tick(40)
    mb.transfer([0xBE, 0xEF])
    finish(host, mb)
    assert mb.results == [[0xDE, 0xAD]]
    assert run(s.received(2)) == [0xBE, 0xEF]


def test_master_to_slave_on_chip():
    """Core 0 = SPI master on uio[0..2], core 1 = SPI slave listening to the same pins
    (uio pins are readable), MISO from the slave on uio[3]: a self-contained loopback."""
    host, board, bench = model_bench(pullup=1 << CS)
    s = SpiSlave(host, 1, sck=SCK, mosi=MOSI, cs=CS, miso=MISO, mode=0)
    m = SpiMaster(host, 0, mosi=MOSI, sck=SCK, cs=CS, miso=MISO, mode=0, sck_hz=2e6)
    run(s.respond([0xC0, 0xFF, 0xEE]))
    run(s.setup())
    run(m.setup())
    bench.tick(50)
    assert run(m.transfer([0x01, 0x02, 0x03])) == [0xC0, 0xFF, 0xEE]
    assert run(s.received(3)) == [1, 2, 3]
