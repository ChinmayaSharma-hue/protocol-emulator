# SPDX-License-Identifier: Apache-2.0
"""fw/demo on the RTL: UART (cores 0/1) + SPI master (core 2) + I2C master (core 3) at once."""
import cocotb

from models.cocotb_env import fw_env, wait_until
from models.i2c_bfm import I2cTarget
from models.spi_bfm import SpiDevice
from models.uart_bfm import UartPeer
from fw.demo.demo import Demo, PINS

CLK = 50_000_000


@cocotb.test()
async def test_fw_demo_all_three(dut):
    p = PINS
    peer = UartPeer(tx_pin=p["UART_RX"], rx_pin=p["UART_TX"], bit_cycles=CLK / 1e6)
    flash = SpiDevice(sck=p["SPI_SCK"], mosi=p["SPI_MOSI"], miso=p["SPI_MISO"],
                      cs=p["SPI_CS"], mode=0, responses=[0xFF, 0xEF, 0x40, 0x18])
    eeprom = I2cTarget(sda=p["I2C_SDA"], scl=p["I2C_SCL"], addr=0x50)
    pull = (1 << p["I2C_SDA"]) | (1 << p["I2C_SCL"]) | (1 << p["SPI_CS"])
    host, board = await fw_env(dut, [peer, flash, eeprom], pullup=pull)
    d = Demo(host, i2c_hz=1_000_000)
    await d.setup()
    await host.wait(500)
    peer.received.clear()
    flash.frames.clear()
    await d.uart.write(b"PEMU")
    peer.send(b"ok")
    assert await d.spi.transfer([0x9F, 0, 0, 0]) == [0xFF, 0xEF, 0x40, 0x18]
    assert await d.i2c.write(0x50, [0x00, 0x12, 0x34])
    assert await d.i2c.write_read(0x50, [0x00], 2) == b"\x12\x34"
    assert [v for v, _, _ in await d.uart.read(2)] == list(b"ok")
    await wait_until(host, lambda: len(peer.received) >= 4, 100000)
    assert bytes(peer.rx_values) == b"PEMU"
    assert board.contention == 0
