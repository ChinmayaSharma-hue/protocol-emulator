""""All three at once": UART (cores 0/1), SPI master (core 2), I2C master (core 3).

Pin plan (see fw/README.md):
    UART TX  uo[4]  (pin 12)      UART RX  ui[3]  (pin 19)
    SPI  CS  uio[0] (pin 0)       MOSI uio[1] (pin 1)   MISO uio[2] (pin 2)   SCK uio[3] (pin 3)
         (Digilent PMOD type 2A order on the top row of the uio PMOD)
    I2C  SCL uio[6] (pin 6)       SDA uio[7] (pin 7)    (PMOD type 6A, bottom row)
    free: uio[4], uio[5], uo[0..3], uo[5], uo[6], ui[0..2], ui[4]

    from fw.demo.demo import Demo
    d = Demo(host)                 # any fw.lib.host host
    await d.setup()
    await d.uart.write(b"hi"); await d.spi.transfer([0x9F, 0, 0, 0]); await d.i2c.scan()
"""

from fw.i2c.i2c import I2cMaster
from fw.spi.spi import SpiMaster
from fw.uart.uart import Uart

PINS = {
    "UART_TX": 12, "UART_RX": 19,
    "SPI_CS": 0, "SPI_MOSI": 1, "SPI_MISO": 2, "SPI_SCK": 3,
    "I2C_SCL": 6, "I2C_SDA": 7,
}
CORES = {"UART_TX": 0, "UART_RX": 1, "SPI": 2, "I2C": 3}


class Demo(object):
    def __init__(self, host, baud=1_000_000, spi_hz=4_000_000, spi_mode=0, i2c_hz=400_000):
        p = PINS
        self.host = host
        self.uart = Uart(host, CORES["UART_TX"], CORES["UART_RX"], tx_pin=p["UART_TX"],
                         rx_pin=p["UART_RX"], baud=baud)
        self.spi = SpiMaster(host, CORES["SPI"], mosi=p["SPI_MOSI"], sck=p["SPI_SCK"],
                             cs=p["SPI_CS"], miso=p["SPI_MISO"], mode=spi_mode,
                             sck_hz=spi_hz)
        self.i2c = I2cMaster(host, CORES["I2C"], sda=p["I2C_SDA"], scl=p["I2C_SCL"],
                             freq=i2c_hz)

    @property
    def sizes(self):
        return {"uart_tx": self.uart.tx_fw.size, "uart_rx": self.uart.rx_fw.size,
                "spi_master": self.spi.fw.size, "i2c_master": self.i2c.fw.size}

    async def setup(self):
        await self.uart.setup(start=False)
        await self.spi.setup(start=False)
        await self.i2c.setup(start=False)
        await self.host.start_many(0xF)          # all four cores start in the same clock
