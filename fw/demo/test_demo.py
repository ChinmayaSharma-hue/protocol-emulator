"""All three protocols at once on the golden model (4 cores, 8 pins, 3 BFMs)."""
from fw.demo.demo import Demo, PINS
from fw.lib.host import run
from fw.lib.sim import model_bench, run_until
from models.i2c_bfm import I2cTarget
from models.spi_bfm import SpiDevice
from models.uart_bfm import UartPeer

CLK = 50_000_000


def demo_env(spi=False):
    p = PINS
    pull = (1 << p["I2C_SDA"]) | (1 << p["I2C_SCL"]) | (1 << p["SPI_CS"])
    host, board, bench = model_bench(pullup=pull, spi=spi)
    peer = board.add(UartPeer(tx_pin=p["UART_RX"], rx_pin=p["UART_TX"], bit_cycles=CLK / 1e6))
    flash = board.add(SpiDevice(sck=p["SPI_SCK"], mosi=p["SPI_MOSI"], miso=p["SPI_MISO"],
                                cs=p["SPI_CS"], mode=0, responses=[0xFF, 0xEF, 0x40, 0x18]))
    eeprom = board.add(I2cTarget(sda=p["I2C_SDA"], scl=p["I2C_SCL"], addr=0x50))
    d = Demo(host)
    run(d.setup())
    bench.tick(1000)
    peer.received.clear()
    flash.frames.clear()
    return d, host, board, peer, flash, eeprom


def test_demo_all_three_concurrently():
    d, host, board, peer, flash, eeprom = demo_env()
    # kick off UART traffic in both directions, then do SPI and I2C while it runs
    run(d.uart.write(b"PEMU"))
    peer.send(b"ok!")
    assert run(d.spi.transfer([0x9F, 0, 0, 0])) == [0xFF, 0xEF, 0x40, 0x18]   # JEDEC ID
    assert run(d.i2c.write(0x50, [0x00, 0x12, 0x34]))
    assert run(d.i2c.write_read(0x50, [0x00], 2)) == b"\x12\x34"
    assert [v for v, _, _ in run(d.uart.read(3))] == list(b"ok!")
    run_until(host, lambda: len(peer.received) >= 4, 200000)
    assert bytes(peer.rx_values) == b"PEMU"
    assert flash.frames == [[0x9F, 0, 0, 0]]
    assert board.contention == 0
    assert sum(d.sizes.values()) <= 4 * 64


def test_demo_front_door():
    d, host, board, peer, flash, eeprom = demo_env(spi=True)
    assert run(d.spi.transfer([0x9F, 0, 0, 0])) == [0xFF, 0xEF, 0x40, 0x18]
    assert run(d.i2c.probe(0x50)) and not run(d.i2c.probe(0x51))
    run(d.uart.write(b"Z"))
    run_until(host, lambda: len(peer.received) >= 1, 100000)
    assert peer.rx_values == [ord("Z")]
