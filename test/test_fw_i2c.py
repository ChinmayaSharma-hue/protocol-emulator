# SPDX-License-Identifier: Apache-2.0
"""fw/i2c master on the RTL through the real host-SPI pins, I2C target BFM on a
wired-AND bus with pull-ups."""
import cocotb

from models.cocotb_env import fw_env
from models.i2c_bfm import I2cTarget
from fw.i2c.i2c import I2cMaster, I2cNack, I2cTimeout


@cocotb.test()
async def test_fw_i2c_write_read_stretch(dut):
    """1 MHz write + repeated-START read with clock stretching on every ACK."""
    tgt = I2cTarget(sda=0, scl=1, addr=0x50, stretch=40)
    host, board = await fw_env(dut, [tgt], pullup=0b11)
    m = I2cMaster(host, 3, sda=0, scl=1, freq=1_000_000)
    await m.setup()
    assert await m.write(0x50, [0x10, 0xDE, 0xAD])
    assert tgt.mem[0x10:0x12] == [0xDE, 0xAD]
    assert await m.write_read(0x50, [0x10], 2) == bytes([0xDE, 0xAD])
    assert board.contention == 0
    assert min(tgt.highs) * 20 >= 260 and min(tgt.lows) * 20 >= 500     # Fm+ (ns)


@cocotb.test()
async def test_fw_i2c_nack_timeout_recover(dut):
    """Address NACK (firmware sends STOP), stretch timeout, bus recovery at 400 kHz."""
    tgt = I2cTarget(sda=0, scl=1, addr=0x3C)
    host, board = await fw_env(dut, [tgt], pullup=0b11)
    m = I2cMaster(host, 0, freq=400_000, timeout_us=30)
    await m.setup()
    try:
        await m.write(0x3D, [1])
        assert False, "expected NACK"
    except I2cNack:
        pass
    await host.wait(300)
    assert tgt.events[-1] == "P"
    tgt.stretch_forever = True
    try:
        await m.write(0x3C, [1, 2])
        assert False, "expected timeout"
    except I2cTimeout:
        pass
    tgt.release()
    assert await m.recover()
    await host.wait(300)
    assert await m.write(0x3C, [0x05, 0x99])
    assert tgt.mem[5] == 0x99


@cocotb.test()
async def test_fw_i2c_target_emulation(dut):
    """fw/i2c/i2c_target.s: external master writes, then reads with host-in-the-loop stretch."""
    from models.cocotb_env import wait_until
    from models.i2c_bfm import I2cMasterBfm
    from fw.i2c.i2c import I2cTargetEmu
    mb = I2cMasterBfm(sda=4, scl=5, half=60)
    host, board = await fw_env(dut, [mb], pullup=0b110000)
    t = I2cTargetEmu(host, 2, sda=4, scl=5, addr=0x42)
    await t.setup()
    await host.wait(100)
    mb.write(0x42, [0x10, 0x20])
    await wait_until(host, lambda: not mb.busy, 40000)
    await host.wait(200)
    assert await t.events() == [("start", 0), ("data", 0x10), ("data", 0x20), ("stop",)]
    mb.read(0x42, 2)
    await host.wait(3000)
    assert mb.busy and mb.stretched > 0          # no data queued yet: SCL stretched
    await t.respond([0xAB, 0xCD])
    await wait_until(host, lambda: not mb.busy, 40000)
    assert mb.results[-1] == {"acks": [True], "data": [0xAB, 0xCD]}
    assert board.contention == 0
