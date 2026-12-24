"""cocotb helpers for running fw/ drivers + BFMs against the RTL through the host SPI pins."""
import os
import sys

_ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
for _p in (_ROOT, os.path.join(_ROOT, "model"), os.path.join(_ROOT, "asm")):
    if _p not in sys.path:
        sys.path.insert(0, _p)

from fw.lib.host import CocotbHost  # noqa: E402
from pemu_host import PemuHost  # noqa: E402

from .board import Board, start_cocotb  # noqa: E402


async def fw_env(dut, devices=(), pullup=0):
    """Reset the DUT, start the board model; returns (host, board)."""
    ph = PemuHost(dut)
    await ph.init()
    board = Board(devices, pullup=pullup)
    start_cocotb(dut, ph, board)
    return CocotbHost(ph), board


async def wait_until(host, cond, max_cycles, step=64):
    n = 0
    while not cond():
        if n >= max_cycles:
            raise TimeoutError("condition not met within %d cycles" % max_cycles)
        await host.wait(step)
        n += step
    return n
