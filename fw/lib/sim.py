"""Golden-model test bench helpers for firmware tests (pemu_iss + test/models/board.py)."""
import os
import sys

_ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
for _p in (os.path.join(_ROOT, "test"), os.path.join(_ROOT, "model"), os.path.join(_ROOT, "asm")):
    if _p not in sys.path:
        sys.path.insert(0, _p)

import pemu_iss  # noqa: E402
from models.board import Board, attach_model  # noqa: E402

from .host import ModelHost  # noqa: E402


def model_bench(devices=(), pullup=0, spi=False):
    """New chip + bench + board with `devices`; returns (host, board, bench)."""
    chip = pemu_iss.Chip()
    bench = pemu_iss.Bench(chip)
    board = Board(devices, pullup=pullup)
    attach_model(bench, board)
    return ModelHost(bench, spi=spi), board, bench


def run_until(host, cond, max_cycles, step=16):
    """Tick the model until cond() is true (checked every `step` cycles)."""
    n = 0
    while not cond():
        if n >= max_cycles:
            raise TimeoutError("condition not met within %d cycles" % max_cycles)
        host.bench.tick(step)
        n += step
    return n
