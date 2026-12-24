"""SPI bus-functional models (one system clock per tick()).

SpiDevice     -- an SPI *slave* (sensor / flash stand-in) for testing master firmware.
SpiMasterBfm  -- an SPI *master* for testing slave / device-emulation firmware.

Modes: mode = CPOL*2 + CPHA.  CPHA=0: data launched before the leading edge (at CS fall
for the first bit, then on every trailing edge) and sampled on the leading edge;
CPHA=1: launched on the leading edge, sampled on the trailing edge.
"""


def _bitorder(word, bits, lsb_first):
    seq = [(word >> i) & 1 for i in range(bits)]
    return seq if lsb_first else seq[::-1]


def _assemble(seq, lsb_first):
    v = 0
    for i, b in enumerate(seq):
        if lsb_first:
            v |= b << i
        else:
            v = (v << 1) | b
    return v


class SpiDevice(object):
    """SPI slave. ``responses``: list of words (consumed one per word on MISO, 0 when
    exhausted) or callable(frame_rx_words) -> word.  ``frames``: list of per-CS-frame
    lists of received MOSI words.  MISO changes ``tco`` clocks after the launching edge
    is seen and is released while CS is high."""

    def __init__(self, sck, mosi, miso, cs, mode=0, bits=8, lsb_first=False,
                 responses=None, tco=1):
        self.sck, self.mosi, self.miso, self.cs = sck, mosi, miso, cs
        self.cpol, self.cpha = (mode >> 1) & 1, mode & 1
        self.bits, self.lsb = bits, lsb_first
        self.responses = responses if responses is not None else []
        self.tco = tco
        self.oe = 0
        self.out = 0
        self.frames = []
        self.active = False
        self.prev_sck = self.cpol
        self.pending = []                    # [(countdown, bit)]
        self.misaligned = 0
        self.edges = 0

    def _next_word(self):
        if callable(self.responses):
            return self.responses(list(self.frames[-1]) if self.frames else []) & 0xFFFF
        return self.responses.pop(0) if self.responses else 0

    def _out_next(self, on_edge):
        if self.txi >= self.bits:
            self.txw = self._next_word()
            self.txseq = _bitorder(self.txw, self.bits, self.lsb)
            self.txi = 0
            self.preloaded = True
        b = self.txseq[self.txi]
        self.txi += 1
        self.pending.append([self.tco, b])

    def tick(self, lv):
        cs = (lv >> self.cs) & 1
        sck = (lv >> self.sck) & 1
        mosi = (lv >> self.mosi) & 1
        for p in self.pending:
            p[0] -= 1
        while self.pending and self.pending[0][0] <= 0:
            b = self.pending.pop(0)[1]
            self.out = (self.out & ~(1 << self.miso)) | (b << self.miso)
        if cs:
            if self.active:
                self.active = False
                if self.rxn:
                    self.misaligned += 1
                if self.preloaded and self.txi == 1 and not callable(self.responses):
                    self.responses.insert(0, self.txw)     # word pre-loaded but never clocked
            self.oe = 0
            self.pending = []
        else:
            if not self.active:
                self.active = True
                self.frames.append([])
                self.rxseq = []
                self.rxn = 0
                self.txi = self.bits
                self.preloaded = False
                self.oe = 1 << self.miso
                if not self.cpha:
                    self._out_next(False)
            elif sck != self.prev_sck:
                self.edges += 1
                lead = sck != self.cpol
                if lead != bool(self.cpha):           # sampling edge
                    self.rxseq.append(mosi)
                    self.rxn += 1
                    self.preloaded = False
                    if self.rxn == self.bits:
                        self.frames[-1].append(_assemble(self.rxseq, self.lsb))
                        self.rxseq, self.rxn = [], 0
                else:                                  # launching edge
                    self._out_next(True)
        self.prev_sck = sck

    @property
    def words(self):
        return [w for f in self.frames for w in f]


class SpiMasterBfm(object):
    """SPI master driving sck/mosi/cs (pin-space indices) and sampling miso.
    ``transfer(words)`` queues one CS-framed transaction; ``results`` collects the
    MISO words of every finished transaction."""

    def __init__(self, sck, mosi, miso, cs, mode=0, bits=8, lsb_first=False, half=10,
                 cs_setup=None, cs_hold=None, gap=None):
        self.sck, self.mosi, self.miso, self.cs = sck, mosi, miso, cs
        self.cpol, self.cpha = (mode >> 1) & 1, mode & 1
        self.bits, self.lsb = bits, lsb_first
        self.half = half
        self.cs_setup = half if cs_setup is None else cs_setup
        self.cs_hold = half if cs_hold is None else cs_hold
        self.gap = 2 * half if gap is None else gap
        self.oe = (1 << sck) | (1 << mosi) | (1 << cs)
        self.lv = {"sck": self.cpol, "mosi": 0, "cs": 1}
        self._apply()
        self.queue = []
        self.results = []
        self.levels = 0
        self._gen = self._proc()

    def _apply(self):
        o = 0
        if self.lv["sck"]:
            o |= 1 << self.sck
        if self.lv["mosi"]:
            o |= 1 << self.mosi
        if self.lv["cs"]:
            o |= 1 << self.cs
        self.out = o

    def transfer(self, words, abort_after_bits=None):
        self.queue.append((list(words), abort_after_bits))

    @property
    def busy(self):
        return bool(self.queue) or self._busy

    def _miso(self):
        return (self.levels >> self.miso) & 1

    def _proc(self):
        self._busy = False
        while True:
            if not self.queue:
                yield
                continue
            self._busy = True
            words, abort = self.queue.pop(0)
            got = []
            self.lv["cs"] = 0
            nbits = 0
            for w in words:
                seq = _bitorder(w, self.bits, self.lsb)
                rx = []
                for i, b in enumerate(seq):
                    if abort is not None and nbits >= abort:
                        break
                    if not self.cpha:
                        self.lv["mosi"] = b
                        for _ in range(self.cs_setup if (i == 0 and not got and not rx)
                                       else self.half):
                            yield
                        rx.append(self._miso())             # sample at the leading edge
                        self.lv["sck"] ^= 1
                        for _ in range(self.half):
                            yield
                        self.lv["sck"] ^= 1                 # trailing edge
                    else:
                        if i == 0 and not got:
                            for _ in range(self.cs_setup):
                                yield
                        self.lv["sck"] ^= 1                 # leading edge
                        self.lv["mosi"] = b
                        for _ in range(self.half):
                            yield
                        rx.append(self._miso())             # sample at the trailing edge
                        self.lv["sck"] ^= 1
                        for _ in range(self.half):
                            yield
                    nbits += 1
                if len(rx) == self.bits:
                    got.append(_assemble(rx, self.lsb))
            for _ in range(self.cs_hold):
                yield
            self.lv["cs"] = 1
            self.results.append(got)
            for _ in range(self.gap):
                yield
            self._busy = False

    def tick(self, lv):
        self.levels = lv
        next(self._gen)
        self._apply()
