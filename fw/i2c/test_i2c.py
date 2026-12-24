"""I2C master firmware on the golden model against the I2cTarget BFM (wired-AND bus with
pull-ups): writes/reads, repeated START, NACK (address/data), clock stretching, stretch
timeout + recovery, bus timing at 100k/400k/1M, scan, randomised traffic, front door."""
import random

import pytest

from fw.lib.host import run
from fw.lib.sim import model_bench
from fw.i2c.i2c import I2cMaster, I2cNack, I2cTimeout, wr, rd, START, STOP, XFER
from models.i2c_bfm import I2cTarget

CLK = 50_000_000
SDA, SCL = 0, 1


def env(freq=400_000, spi=False, timeout_us=2000, **tk):
    host, board, bench = model_bench(pullup=(1 << SDA) | (1 << SCL), spi=spi)
    tgt = board.add(I2cTarget(sda=SDA, scl=SCL, **tk))
    m = I2cMaster(host, 0, sda=SDA, scl=SCL, freq=freq, timeout_us=timeout_us)
    run(m.setup())
    bench.tick(100)
    return m, tgt, host, board


def test_write_then_read_back_repeated_start():
    m, t, host, board = env()
    assert run(m.write(0x50, [0x20, 0xDE, 0xAD, 0xBE, 0xEF]))
    assert t.mem[0x20:0x24] == [0xDE, 0xAD, 0xBE, 0xEF]
    assert run(m.write_read(0x50, [0x21], 3)) == bytes([0xAD, 0xBE, 0xEF])
    host.bench.tick(400)
    ev = [e if isinstance(e, str) else e[0] for e in t.events]
    assert ev == ["S", "A", "W", "W", "W", "W", "W", "P",
                  "S", "A", "W", "Sr", "A", "R", "R", "R", "P"]
    assert [e[2] for e in t.events if e[0] == "R"] == [True, True, False]   # ACK, ACK, NACK
    assert board.contention == 0


def test_plain_read_continues_pointer():
    m, t, host, board = env(mem=list(range(256)))
    assert run(m.write(0x50, [0x80]))
    assert run(m.read(0x50, 4)) == bytes([0x80, 0x81, 0x82, 0x83])


def test_address_nack_aborts_transaction():
    m, t, host, board = env(addr=0x42)
    with pytest.raises(I2cNack):
        run(m.write(0x43, [1, 2, 3]))
    host.bench.tick(800)
    assert t.events[-1] == "P"                        # firmware sent STOP itself
    assert not any(e[0] == "W" for e in t.events if isinstance(e, tuple))
    assert run(m.write(0x42, [5, 6]))                 # bus usable right after
    assert t.mem[5] == 6


def test_data_nack_mid_write():
    m, t, host, board = env(nack_after=2)
    assert run(m.write(0x50, [0x10, 1, 2, 3, 4], check=False)) is False
    host.bench.tick(800)
    ws = [e for e in t.events if isinstance(e, tuple) and e[0] == "W"]
    assert [w[1] for w in ws] == [0x10, 1, 2]         # bytes after the NACK were not sent
    assert ws[-1][2] is False and t.events[-1] == "P"
    assert t.mem[0x10] == 1


def test_read_nack_address_returns_none():
    m, t, host, board = env(nack_addr=True)
    assert run(m.read(0x50, 2, check=False)) is None
    with pytest.raises(I2cNack):
        run(m.read(0x50, 2))


@pytest.mark.parametrize("stretch,on", [(40, "ack"), (300, "ack"), (25, "all")])
def test_clock_stretching(stretch, on):
    m, t, host, board = env(stretch=stretch, stretch_on=on)
    data = [0x33, 9, 8, 7]
    assert run(m.write(0x50, data))
    assert run(m.write_read(0x50, [0x33], 3)) == bytes([9, 8, 7])
    assert max(t.lows) >= stretch                      # SCL really was held low


def test_stretch_timeout_and_recovery():
    m, t, host, board = env(timeout_us=50)
    t.stretch_forever = True
    with pytest.raises(I2cTimeout):
        run(m.write(0x50, [1, 2, 3]))
    t.release()                                       # target lets go of SCL, still in ACK
    host.bench.tick(200)
    assert run(m.recover())                           # 9 clocks + STOP free the bus
    host.bench.tick(500)
    assert t.events[-1] == "P" and t.state == "idle"
    assert run(m.write(0x50, [0x40, 0x99]))           # next transaction works
    assert t.mem[0x40] == 0x99


@pytest.mark.parametrize("freq", [100_000, 400_000, 1_000_000])
def test_bus_timing(freq):
    """SCL period and tLOW/tHIGH against the I2C spec minima (standard / fast / fast+)."""
    m, t, host, board = env(freq=freq)
    assert run(m.write(0x50, [0x00, 0x55, 0xAA]))
    spec = {100_000: (4.7, 4.0, 4.7), 400_000: (1.3, 0.6, 1.3), 1_000_000: (0.5, 0.26, 0.5)}
    t_low, t_high, _ = spec[freq]
    us = 1e6 / CLK
    assert min(t.lows) * us >= t_low
    assert min(t.highs) * us >= t_high
    periods = [b - a for a, b in zip(t.rises, t.rises[1:])]
    inbyte = min(periods)
    f = CLK / inbyte
    assert 0.85 * freq <= f <= freq * 1.001, f        # in-byte bit rate (sync adds a little)


def test_scan():
    host, board, bench = model_bench(pullup=0b11)
    for a in (0x1D, 0x50, 0x68):
        board.add(I2cTarget(sda=SDA, scl=SCL, addr=a))
    m = I2cMaster(host, 0, freq=1_000_000)
    run(m.setup())
    assert run(m.scan()) == [0x1D, 0x50, 0x68]


def test_raw_command_words():
    """Low-level command interface: START-only, XFER-only and STOP-only words."""
    m, t, host, board = env(mem=[0x5A] * 256)
    res = run(m.run_cmds([START, wr(0xA0), wr(0x07), START, wr(0xA1), rd(True), STOP]))
    assert [w & 1 for w in res[:3]] == [0, 0, 0]
    assert (res[3] >> 1) & 0xFF == 0x5A
    host.bench.tick(500)
    assert t.events[-1] == "P" and "Sr" in t.events


@pytest.mark.parametrize("seed", range(6))
def test_random_traffic(seed):
    rng = random.Random(seed)
    freq = rng.choice([400_000, 1_000_000, 1_000_000])    # 100 kHz covered by test_bus_timing
    stretch = rng.choice([0, 0, 10, 60])
    m, t, host, board = env(freq=freq, stretch=stretch,
                            stretch_on=rng.choice(["ack", "all"]))
    shadow = list(t.mem)
    for _ in range(3):
        reg = rng.randrange(200)
        data = [rng.randrange(256) for _ in range(rng.randint(1, 6))]
        assert run(m.write(0x50, [reg] + data))
        shadow[reg:reg + len(data)] = data
        r = rng.randrange(200)
        n = rng.randint(1, 5)
        assert run(m.write_read(0x50, [r], n)) == bytes(shadow[r:r + n])
    assert board.contention == 0


def test_front_door():
    m, t, host, board = env(freq=1_000_000, spi=True)
    assert run(m.write(0x50, [0x01, 0x77]))
    assert run(m.write_read(0x50, [0x01], 1)) == b"\x77"


def test_size():
    host, _, _ = model_bench()
    assert I2cMaster(host).fw.size <= 64
    assert XFER == 0x800


# ----------------------------------------------------------------------------- target emulation
from fw.i2c.i2c import I2cTargetEmu  # noqa: E402
from models.i2c_bfm import I2cMasterBfm  # noqa: E402
from fw.lib.sim import run_until  # noqa: E402


def target_env(half=125, addr=0x42, spi=False):
    host, board, bench = model_bench(pullup=(1 << SDA) | (1 << SCL), spi=spi)
    mb = board.add(I2cMasterBfm(sda=SDA, scl=SCL, half=half))
    t = I2cTargetEmu(host, 0, sda=SDA, scl=SCL, addr=addr)
    run(t.setup())
    bench.tick(100)
    return t, mb, host, board


def drain(t, host, mb, feed=()):
    """Run until the BFM master is idle, feeding read bytes when the target stretches."""
    feed = list(feed)
    ev = []
    n = 0
    while mb.busy:
        n += 1
        assert n < 500, ("BFM master stuck", ev, mb.results)
        host.bench.tick(200)
        ev += run(t.events())
        if feed and run(host.levels(0))[0] == 0:
            run(t.respond(feed[:4]))
            feed = feed[4:]
    host.bench.tick(400)
    return ev + run(t.events())


@pytest.mark.parametrize("half", [125, 60, 25])           # 200 kHz, 417 kHz, 1 MHz
def test_target_write_read(half):
    t, mb, host, board = target_env(half)
    mb.write(0x42, [0x10, 0x20, 0x30])
    ev = drain(t, host, mb)
    assert ev == [("start", 0), ("data", 0x10), ("data", 0x20), ("data", 0x30), ("stop",)]
    mb.write_read(0x42, [0x05], 3)
    ev = drain(t, host, mb, feed=[0xA1, 0xB2, 0xC3])
    assert ev[:3] == [("start", 0), ("data", 0x05), ("start", 1)]
    assert mb.results[-1] == {"acks": [True, True, True], "data": [0xA1, 0xB2, 0xC3]}
    assert board.contention == 0


def test_target_ignores_other_addresses():
    t, mb, host, board = target_env()
    mb.write(0x43, [1, 2])
    mb.read(0x41, 1)
    ev = drain(t, host, mb)
    assert ev == [] and mb.results[0]["acks"] == [False] and mb.results[1]["acks"] == [False]
    mb.write(0x42, [9])
    assert drain(t, host, mb) == [("start", 0), ("data", 9), ("stop",)]


def test_target_stretches_until_host_responds():
    t, mb, host, board = target_env(half=25)
    mb.read(0x42, 2)
    host.bench.tick(3000)                     # host is "slow": SCL held low meanwhile
    assert mb.busy and mb.stretched > 1000
    run(t.respond([0x5A, 0xA5]))
    drain(t, host, mb)
    assert mb.results[-1]["data"] == [0x5A, 0xA5]


def test_target_rx_full_stretches_not_drops():
    t, mb, host, board = target_env(half=25)
    mb.write(0x42, list(range(8)))            # 9 events > 4-deep RX FIFO
    host.bench.tick(6000)
    assert mb.busy                            # stalled by the full FIFO
    ev = drain(t, host, mb)
    assert ev == [("start", 0)] + [("data", i) for i in range(8)] + [("stop",)]


def test_pemu_master_talks_to_pemu_target():
    """Two PEMU chips on one bus: chip A's I2C master firmware, chip B's target firmware.
    (One chip cannot do both on the same pins: pin ownership is per core.)"""
    import pemu_iss
    from models.board import Board, attach_model
    from fw.lib.host import ModelHost

    class ChipDev(object):
        """Second PEMU chip as a board device (its uio drive joins the wired-AND bus)."""
        def __init__(self):
            self.chip = pemu_iss.Chip()
            self.bench = pemu_iss.Bench(self.chip)
            self.oe = self.out = 0

        def tick(self, lv):
            uo, uio, oe = self.chip.step(0x80, lv & 0xFF)
            self.bench.uo, self.bench.uio_out, self.bench.uio_oe = uo, uio, oe
            self.oe, self.out = oe & 0b11, uio & 0b11

    host, board, bench = model_bench(pullup=0b11)
    b = board.add(ChipDev())
    hb = ModelHost(b.bench)
    hb.wait = lambda n: bench.tick(n)         # time advances through chip A's bench
    m = I2cMaster(host, 0, freq=400_000)
    run(m.setup())
    t = I2cTargetEmu(hb, 2, addr=0x42)
    run(t.setup())
    run(t.respond([0xC0, 0xDE]))
    bench.tick(200)
    assert run(m.write(0x42, [0x01, 0x02]))
    bench.tick(500)
    assert run(t.events()) == [("start", 0), ("data", 1), ("data", 2), ("stop",)]
    assert run(m.write_read(0x42, [0x03], 2)) == b"\xc0\xde"   # (RX FIFO full would stretch)
    assert run(t.events())[:3] == [("start", 0), ("data", 3), ("start", 1)]
    assert not run(m.probe(0x43))


def test_target_size():
    host, _, _ = model_bench()
    assert I2cTargetEmu(host).fw.size <= 64
