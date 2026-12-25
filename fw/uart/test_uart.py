"""UART firmware on the golden model against the UartPeer BFM (randomised configs,
baud mismatch, framing/parity errors, break, glitches, overrun, max baud, front door)."""
import random

import pytest

from fw.lib.host import run
from fw.lib.sim import model_bench, run_until
from fw.uart.uart import Uart
from models.uart_bfm import UartPeer

CLK = 50_000_000
TX_PIN, RX_PIN = 8, 16          # chip TX on uo[0], chip RX on ui[0]


def make(baud, peer_baud=None, spi=False, **cfg):
    host, board, bench = model_bench(spi=spi)
    u = Uart(host, 0, 1, tx_pin=TX_PIN, rx_pin=RX_PIN, baud=baud, **cfg)
    pb = (peer_baud or baud)
    peer = board.add(UartPeer(tx_pin=RX_PIN, rx_pin=TX_PIN, bit_cycles=CLK / pb,
                              data_bits=u.data_bits, parity=u.parity,
                              stop_bits=u.stop_bits))
    run(u.setup())
    bench.tick(int(14 * CLK / baud) + 20)         # idle line before traffic
    peer.received.clear()                         # drop the power-up edge (pin low at reset)
    return u, peer, host


def wait_peer(host, peer, n, u):
    run_until(host, lambda: len(peer.received) >= n and not peer.tx_busy,
              int(u.bit_cycles * 14 * (n + 2)) + 2000)


def rand_cfg(rng):
    return dict(data_bits=rng.randint(5, 9), parity=rng.choice("NEO"),
                stop_bits=rng.choice([1, 2]))


@pytest.mark.parametrize("seed", range(8))
def test_tx_random_config(seed):
    rng = random.Random(seed)
    baud = rng.choice([9600 * 52, 115200 * 4, 1_000_000, 2_000_000, 3_000_000,
                       rng.randint(300_000, 4_000_000)])
    cfg = rand_cfg(rng)
    u, peer, host = make(baud, **cfg)
    data = [rng.randrange(1 << cfg["data_bits"]) for _ in range(10)]
    run(u.write(data))
    wait_peer(host, peer, len(data), u)
    assert peer.received == [(v, False, False) for v in data], (cfg, baud)


@pytest.mark.parametrize("seed", range(8))
def test_rx_random_config(seed):
    rng = random.Random(100 + seed)
    baud = rng.choice([460_800, 1_000_000, 1_500_000, 2_500_000,
                       rng.randint(200_000, 3_000_000)])
    cfg = rand_cfg(rng)
    u, peer, host = make(baud, **cfg)
    data = [rng.randrange(1 << cfg["data_bits"]) for _ in range(12)]
    got = []
    for chunk in (data[:4], data[4:8], data[8:]):         # host drains between bursts
        peer.send(chunk)
        got += run(u.read(len(chunk)))
    assert got == [(v, False, False) for v in data], (cfg, baud)


@pytest.mark.parametrize("err", [-0.03, -0.02, 0.0, 0.02, 0.03])
def test_rx_baud_mismatch_back_to_back(err):
    baud = 1_000_000
    u, peer, host = make(baud, peer_baud=baud * (1 + err))
    data = [0x00, 0xFF, 0x55, 0xAA]
    peer.send(data)                                   # zero gap between frames
    assert run(u.read(4)) == [(v, False, False) for v in data]


@pytest.mark.parametrize("err", [-0.02, 0.02])
def test_tx_baud_mismatch(err):
    """Our TX read by a peer whose clock is 2 % off."""
    baud = 1_000_000
    host, board, bench = model_bench()
    u = Uart(host, 0, None, tx_pin=TX_PIN, baud=baud)
    peer = board.add(UartPeer(rx_pin=TX_PIN, bit_cycles=CLK / baud,
                              rx_bit_cycles=CLK / (baud * (1 + err))))
    run(u.setup())
    bench.tick(700)
    peer.received.clear()
    data = list(range(0, 256, 37))
    run(u.write(data))
    wait_peer(host, peer, len(data), u)
    assert peer.rx_values == data and not any(fe for _, fe, _ in peer.received)


def test_rx_framing_error_and_break_then_recovery():
    u, peer, host = make(1_000_000)
    peer.send([0x41])
    peer.send([0x42], frame_error=True)
    peer.send_break(20)
    peer.send([0x43, 0x44])
    got = run(u.read(5))
    assert got[0] == (0x41, False, False)
    assert got[1] == (0x42, True, False)
    assert got[2] == (0x00, True, False)                # break: NUL + FE, reported once
    assert got[3:] == [(0x43, False, False), (0x44, False, False)]
    host.bench.tick(2000)
    assert run(u.read_avail()) == []


def test_rx_parity_error_flag():
    u, peer, host = make(1_000_000, parity="E")
    peer.send([0x10])
    peer.send([0x11], parity_error=True)
    peer.send([0x12])
    assert run(u.read(3)) == [(0x10, False, False), (0x11, False, True), (0x12, False, False)]


def test_rx_glitch_rejected():
    u, peer, host = make(1_000_000)
    peer.glitch(10)                                   # 10 clocks << half a bit (25 clocks)
    peer.send([0x5A])
    assert run(u.read(1)) == [(0x5A, False, False)]
    host.bench.tick(1500)
    assert run(u.read_avail()) == []


def test_rx_overrun_counted():
    u, peer, host = make(2_000_000)
    peer.send(list(range(7)))                         # nobody reads: 4 fit, 3 dropped
    run_until(host, lambda: not peer.tx_busy, 20000)
    host.bench.tick(200)
    assert run(u.overruns()) == 3
    assert run(u.read(4)) == [(v, False, False) for v in range(4)]
    peer.send([0x77])
    assert run(u.read(1)) == [(0x77, False, False)]


def test_tx_break_and_9bit():
    u, peer, host = make(1_000_000, data_bits=9, parity="O", stop_bits=2)
    run(u.write([0x1FF, 0x100, 0x0AA]))
    run(u.send_break(2))
    run(u.write([0x003]))
    wait_peer(host, peer, 5, u)
    assert peer.received[:3] == [(0x1FF, False, False), (0x100, False, False),
                                 (0x0AA, False, False)]
    assert peer.received[3][0] == 0 and peer.received[3][1]           # break seen as FE
    assert peer.received[4] == (0x003, False, False)


def test_tx_inverted():
    host, board, bench = model_bench()
    u = Uart(host, 0, None, tx_pin=TX_PIN, baud=1_000_000, invert=True)
    run(u.setup())
    bench.record = []
    run(u.write([0x01]))
    run(u.flush())
    lv = [(r[0] & 1) for r in bench.record]
    assert lv[0] == 0 and lv[-1] == 0                 # idle low
    assert 1 in lv                                    # inverted start bit high


def test_tx_back_to_back_rate():
    """Frames leave with zero idle time while the FIFO is fed: 10 frames take 10 frame times."""
    u, peer, host = make(2_000_000)
    host.bench.record = []
    data = list(range(10))
    run(u.write(data))
    wait_peer(host, peer, 10, u)
    lv = [r[0] & 1 for r in host.bench.record]
    first = lv.index(0)
    last_rise = max(i for i in range(1, len(lv)) if lv[i] == 1 and lv[i - 1] == 0)
    frames = (last_rise - first) / (10 * u.bit_cycles)
    assert 9.0 < frames < 9.95, frames                # last stop bit starts at 9.9 frames


@pytest.mark.parametrize("baud,err", [(6_250_000, 0.0), (6_250_000, 0.01), (5_000_000, -0.015),
                                      (12_500_000, None), (25_000_000, None)])
def test_max_baud(baud, err):
    if err is None:                                   # TX only (RX limit is f_clk/8)
        host, board, bench = model_bench()
        u = Uart(host, 0, None, tx_pin=TX_PIN, baud=baud)
        peer = board.add(UartPeer(rx_pin=TX_PIN, bit_cycles=CLK / baud))
        run(u.setup())
        bench.tick(100)
        peer.received.clear()
        run(u.write([0x00, 0xA5, 0xFF, 0x3C]))
        wait_peer(host, peer, 4, u)
        assert peer.received == [(v, False, False) for v in (0x00, 0xA5, 0xFF, 0x3C)]
        return
    u, peer, host = make(baud, peer_baud=baud * (1 + err))
    data = [0x00, 0xA5, 0xFF, 0x3C]
    peer.send(data)
    assert run(u.read(4)) == [(v, False, False) for v in data]
    assert u.rx_t == CLK // baud


def test_rx_rejects_too_fast():
    host, _, _ = model_bench()
    with pytest.raises(ValueError):
        Uart(host, None, 1, baud=7_000_000)


def test_internal_loopback_tx_to_rx():
    """RX core listens to the chip's own TX pin (uo pins read back their driven value)."""
    host, board, bench = model_bench()
    u = Uart(host, 0, 1, tx_pin=TX_PIN, rx_pin=TX_PIN, baud=3_000_000, parity="E")
    run(u.setup())
    data = [random.Random(7).randrange(256) for _ in range(16)]
    got = []
    for i in range(0, 16, 4):
        run(u.write(data[i:i + 4]))
        got += run(u.read(4))
    assert got == [(v, False, False) for v in data]


def test_front_door_spi_host():
    """Same driver through the model's real host-SPI pins (HostDriver)."""
    u, peer, host = make(1_000_000, spi=True, parity="O")
    run(u.write(b"PEMU"))
    peer.send(b"ok")
    wait_peer(host, peer, 4, u)
    assert bytes(peer.rx_values) == b"PEMU"
    assert [v for v, _, _ in run(u.read(2))] == list(b"ok")


def test_sizes():
    host, _, _ = model_bench()
    u = Uart(host, 0, 1)
    assert u.tx_fw.size == 4 and u.rx_fw.size == 22
