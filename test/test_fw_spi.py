# SPDX-License-Identifier: Apache-2.0
"""fw/spi (master + slave) on the RTL through the real host-SPI pins."""
import random

import cocotb

from models.cocotb_env import fw_env, wait_until
from models.spi_bfm import SpiDevice, SpiMasterBfm
from fw.spi.spi import SpiMaster, SpiSlave


@cocotb.test()
async def test_fw_spi_master_modes(dut):
    """All four modes, random word sizes / bit order, max SCK for mode 0."""
    rng = random.Random(3)
    host, board = await fw_env(dut, pullup=1 << 2)
    for mode in range(4):
        bits = rng.choice([8, 16, rng.randint(3, 15)])
        lsb = rng.random() < 0.5
        resp = [rng.randrange(1 << bits) for _ in range(3)]
        tx = [rng.randrange(1 << bits) for _ in range(3)]
        board.devices = []
        dev = board.add(SpiDevice(sck=1, mosi=0, miso=3, cs=2, mode=mode, bits=bits,
                                  lsb_first=lsb, responses=list(resp)))
        m = SpiMaster(host, 0, mosi=0, sck=1, cs=2, miso=3, mode=mode, bits=bits,
                      lsb_first=lsb, sck_hz="max" if mode == 0 else 2e6)
        await m.setup()
        await host.wait(50)
        dev.frames.clear()
        got = await m.transfer(tx)
        await m.idle()
        assert dev.frames == [tx], (mode, bits, lsb)
        assert got == resp, (mode, bits, lsb)
    assert board.contention == 0


@cocotb.test()
async def test_fw_spi_master_hold_read(dut):
    """CS held across a command + NOTX read, then released."""
    host, board = await fw_env(dut, pullup=1 << 2)
    dev = board.add(SpiDevice(sck=1, mosi=0, miso=3, cs=2, mode=3,
                              responses=[0, 0, 0xCA, 0xFE, 0xBA]))
    m = SpiMaster(host, 0, mode=3, sck_hz=4e6, fill=0xFF)
    await m.setup()
    await host.wait(50)
    dev.frames.clear()
    assert await m.transfer([0x0B, 0x00], hold=True) == [0, 0]
    assert await m.read(3) == [0xCA, 0xFE, 0xBA]
    await m.idle()
    assert dev.frames == [[0x0B, 0x00, 0xFF, 0xFF, 0xFF]]


@cocotb.test()
async def test_fw_spi_slave(dut):
    """Device emulation: external master (mode 0 and 3) at ~3.1 MHz SCK (half = 8 clocks)."""
    for mode in (0, 3):
        host, board = await fw_env(dut, pullup=1 << 18)
        mb = board.add(SpiMasterBfm(sck=16, mosi=17, miso=0, cs=18, mode=mode, half=8))
        s = SpiSlave(host, 1, sck=16, mosi=17, cs=18, miso=0, mode=mode)
        await s.respond([0x12, 0x34, 0x56])
        await s.setup()
        await host.wait(50)
        mb.transfer([0xA1, 0xB2, 0xC3])
        await wait_until(host, lambda: not mb.busy, 20000)
        assert mb.results == [[0x12, 0x34, 0x56]], mode
        assert await s.received(3) == [0xA1, 0xB2, 0xC3]
        mb.transfer([0x01])
        await wait_until(host, lambda: not mb.busy, 20000)
        assert mb.results[1] == [0xFF]
        assert board.contention == 0
