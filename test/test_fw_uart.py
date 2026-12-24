# SPDX-License-Identifier: Apache-2.0
"""fw/uart on the RTL through the real host-SPI pins (same firmware + BFM as fw/uart/test_uart.py)."""
import random

import cocotb

from models.cocotb_env import fw_env, wait_until
from models.uart_bfm import UartPeer
from fw.uart.uart import Uart

CLK = 50_000_000


@cocotb.test()
async def test_fw_uart_tx_random_configs(dut):
    """TX with randomised data bits / parity / stop bits / baud."""
    rng = random.Random(1)
    host, board = await fw_env(dut)
    for _ in range(2):
        cfg = dict(data_bits=rng.randint(5, 9), parity=rng.choice("NEO"),
                   stop_bits=rng.choice([1, 2]))
        baud = rng.choice([1_000_000, 2_500_000, 3_125_000])
        u = Uart(host, 0, None, tx_pin=8, baud=baud, **cfg)
        board.devices = []
        peer = board.add(UartPeer(rx_pin=8, bit_cycles=CLK / baud, **cfg))
        await u.setup()
        await host.wait(int(14 * CLK / baud))
        peer.received.clear()
        data = [rng.randrange(1 << cfg["data_bits"]) for _ in range(6)]
        await u.write(data)
        await wait_until(host, lambda: len(peer.received) >= len(data),
                         int(14 * CLK / baud) * 8 + 4000)
        assert peer.received == [(v, False, False) for v in data], (cfg, baud)


@cocotb.test()
async def test_fw_uart_rx_mismatch_and_errors(dut):
    """RX at 1 MBd from a peer 2 % fast, back-to-back frames, framing + parity errors."""
    host, board = await fw_env(dut)
    baud = 1_000_000
    u = Uart(host, None, 1, rx_pin=16, baud=baud, parity="E")
    peer = board.add(UartPeer(tx_pin=16, bit_cycles=CLK / (baud * 1.02), parity="E"))
    await u.setup()
    await host.wait(800)
    peer.send([0x00, 0xFF, 0x5A])
    peer.send([0x42], frame_error=True)
    got = await u.read(4)
    peer.send([0x24], parity_error=True)
    got += await u.read(1)
    assert got == [(0x00, False, False), (0xFF, False, False), (0x5A, False, False),
                   (0x42, True, False), (0x24, False, True)]


@cocotb.test()
async def test_fw_uart_internal_loopback(dut):
    """Core 0 TX on uo[0] -> core 1 RX reading the same pin, 6.25 MBd-class (3.125 MBd, T=16)."""
    host, board = await fw_env(dut)
    u = Uart(host, 0, 1, tx_pin=8, rx_pin=8, baud=3_125_000, data_bits=8, parity="O")
    await u.setup()
    data = [0x00, 0xFF, 0x81, 0x7E]
    await u.write(data)
    assert await u.read(4) == [(v, False, False) for v in data]
