"""Board-level pad resolution shared by the golden-model tests and the cocotb RTL tests.

Pin-space indices are the chip's physical ones (docs/ARCHITECTURE.md section 2):
0..7 = uio[0..7] (bidirectional), 8..14 = uo[0..6] (chip outputs), 16..20 = ui[0..4]
(chip inputs, driven only by devices).

A *device* is any object with
    dev.tick(levels)   called once per system clock with the board level of every pin
                       (int bitmask over the pin space, as seen right now)
    dev.oe, dev.out    int bitmasks over the pin space: what the device drives *after* tick
Several devices driving the same pin are wired-AND (open drain friendly).  Pull-ups
(``Board.pullup`` mask, uio and ui pins) define undriven levels; undriven pins without a
pull-up read 0.  ``Board.contention`` counts cycles where the chip and a device drive
opposite values on a uio pin.

Adapters:
    attach_model(bench, board)        -> golden model (pemu_iss.Bench hook)
    start_cocotb(dut, pemu_host, board) -> cocotb coroutine driving uio_in / ui[4:0]
"""

UIO_MASK = 0xFF
UI_SHIFT = 16
UI_MASK = 0x1F << UI_SHIFT


def bit(v, i):
    return (v >> i) & 1


class Board(object):
    def __init__(self, devices=(), pullup=0):
        self.devices = list(devices)
        self.pullup = pullup
        self.contention = 0
        self.cycle = 0
        self.levels = 0

    def add(self, dev):
        self.devices.append(dev)
        return dev

    def _ext(self):
        oe = 0
        val = -1
        for d in self.devices:
            oe |= d.oe
            val &= (d.out | ~d.oe)
        return oe, val & oe

    def resolve(self, uo, uio_out, uio_oe, count=False):
        """Return (levels, ui_low5, uio_in8) for the given chip outputs and current drives."""
        eoe, ev = self._ext()
        uio = 0
        for k in range(8):
            m = 1 << k
            c, e = uio_oe & m, eoe & m
            if c and e:
                v = uio_out & ev & m
                if count and (uio_out ^ ev) & m:
                    self.contention += 1
            elif c:
                v = uio_out & m
            elif e:
                v = ev & m
            else:
                v = self.pullup & m
            uio |= v
        ui = ((ev & eoe) | (self.pullup & ~eoe)) & UI_MASK
        levels = uio | ((uo & 0x7F) << 8) | ui
        return levels, ui >> UI_SHIFT, uio

    def step(self, uo, uio_out, uio_oe):
        """One clock: devices observe the bus, update their drives; returns pad inputs
        (ui_low5, uio_in8) to present at the next clock edge."""
        lv, _, _ = self.resolve(uo, uio_out, uio_oe)
        self.levels = lv
        for d in self.devices:
            d.tick(lv)
        self.cycle += 1
        _, ui, uio = self.resolve(uo, uio_out, uio_oe, count=True)
        return ui, uio


def attach_model(bench, board):
    """Install `board` as a pemu_iss.Bench hook (call before bench.tick)."""
    bench.pullup = board.pullup & UIO_MASK

    def hook(b):
        lv, _, _ = board.resolve(b.uo, b.uio_out, b.uio_oe)
        board.levels = lv
        for d in board.devices:
            d.tick(lv)
        board.cycle += 1
        eoe, ev = board._ext()
        b.uio_ext_oe = eoe & UIO_MASK
        b.uio_ext = ev & UIO_MASK
        _, ui, uio = board.resolve(b.uo, b.uio_out, b.uio_oe, count=True)
        b.ui_ext = ui
    bench.hooks.append(hook)
    return hook


def _int(sig):
    try:
        return int(sig.value)
    except ValueError:                       # X/Z bits -> resolve to 0
        s = str(sig.value)
        return int("".join("1" if ch == "1" else "0" for ch in s), 2)


def start_cocotb(dut, pemu_host, board):
    """Start a cocotb task that runs `board` every clock against the DUT pins."""
    import cocotb
    from cocotb.triggers import FallingEdge

    async def run():
        while True:
            await FallingEdge(dut.clk)
            ui, uio = board.step(_int(dut.uo_out), _int(dut.uio_out), _int(dut.uio_oe))
            dut.uio_in.value = uio
            pemu_host.set_ui_low(ui)
    return cocotb.start_soon(run())
