"""I2C target (slave) bus-functional model, one system clock per tick().

Open drain: the model only ever pulls SDA/SCL low or releases them; combine with
``Board(pullup=...)`` for the wired-AND bus.  Behaves like a small register device /
EEPROM: the first byte written after the address sets the register pointer, further
written bytes go to mem[ptr++]; reads return mem[ptr++].

Features / error injection
    addr              7-bit address (other addresses are NACKed / ignored)
    nack_addr         NACK its own address (device "busy")
    nack_after        NACK the data byte with this index (0-based) of a write
    stretch           clocks to hold SCL low after each SCL falling edge (0 = none);
    stretch_on        "all" (every bit) or "ack" (only after the 9th bit of a byte)
    stretch_forever   hold SCL low forever after the next address byte (timeout test)
    tco               clocks between SCL fall and the SDA change (data hold time)
Monitoring: ``events`` list of "S", "Sr", "P", ("W", byte, acked), ("R", byte, master_ack);
``writes`` per transaction; ``bit_times`` (cycle stamps of SCL rises).
"""


class I2cTarget(object):
    def __init__(self, sda, scl, addr=0x50, mem=None, nack_addr=False, nack_after=None,
                 stretch=0, stretch_on="ack", tco=2):
        self.sda, self.scl = sda, scl
        self.addr = addr
        self.mem = list(mem) if mem is not None else [0] * 256
        self.nack_addr, self.nack_after = nack_addr, nack_after
        self.stretch, self.stretch_on = stretch, stretch_on
        self.stretch_forever = False
        self.tco = tco
        self.ptr = 0
        self.oe = 0
        self.out = 0
        self.events = []
        self.state = "idle"
        self.prev = (1, 1)
        self.n = 0
        self.sh = 0
        self.byte_idx = 0
        self.sda_low = False
        self.scl_hold = 0
        self.pending = None            # [countdown, sda_low]
        self.in_txn = False
        self.now = 0
        self.rises = []
        self.highs = []                # measured SCL high times (clocks)
        self.lows = []
        self._last_edge = None

    # -------------------------------------------------------------- helpers
    def _set_sda(self, low, delay=None):
        d = self.tco if delay is None else delay
        if d <= 0:
            self.sda_low = low
        else:
            self.pending = [d, low]

    def _drive(self):
        oe = 0
        if self.sda_low:
            oe |= 1 << self.sda
        if self.scl_hold:
            oe |= 1 << self.scl
        self.oe = oe
        self.out = 0

    def _tx_bit(self):
        return (self.txb >> (7 - self.n)) & 1

    # -------------------------------------------------------------- clock
    def tick(self, lv):
        self.now += 1
        sda, scl = (lv >> self.sda) & 1, (lv >> self.scl) & 1
        psda, pscl = self.prev
        if self.pending:
            self.pending[0] -= 1
            if self.pending[0] <= 0:
                self.sda_low = self.pending[1]
                self.pending = None
        if self.scl_hold and self.scl_hold is not True:
            self.scl_hold -= 1
        if scl != pscl:
            if self._last_edge is not None:
                (self.highs if pscl else self.lows).append(self.now - self._last_edge)
            self._last_edge = self.now

        if scl and pscl and psda != sda:                 # START / STOP
            if not sda:
                self.events.append("Sr" if self.in_txn else "S")
                self.in_txn = True
                self.state, self.n, self.sh = "addr", 0, 0
                self.sda_low = False
                self.pending = None
            else:
                self.events.append("P")
                self.in_txn = False
                self.state = "idle"
                self.sda_low = False
                self.pending = None
        elif scl and not pscl:                           # SCL rising: sample
            self.rises.append(self.now)
            if self.state in ("addr", "write"):
                if self.n < 8:
                    self.sh = ((self.sh << 1) | sda) & 0xFF
                self.n += 1
            elif self.state == "read":
                if self.n == 8:
                    self.master_ack = sda == 0
                self.n += 1
        elif pscl and not scl:                           # SCL falling: drive
            self._fall()
        self.prev = (sda, scl)
        self._drive()

    def _fall(self):
        st = self.state
        stretch = 0
        if st in ("addr", "write"):
            if self.n == 8:                              # byte complete -> ACK slot
                b = self.sh
                if st == "addr":
                    ok = (b >> 1) == self.addr and not self.nack_addr
                    self.rw = b & 1
                    self.byte_idx = 0
                    self.events.append(("A", b, ok))
                else:
                    ok = self.nack_after is None or self.byte_idx != self.nack_after
                    self.events.append(("W", b, ok))
                    if ok:
                        if self.byte_idx == 0:
                            self.ptr = b
                        else:
                            self.mem[self.ptr & 0xFF] = b
                            self.ptr = (self.ptr + 1) & 0xFF
                    self.byte_idx += 1
                self.acking = ok
                if ok:
                    self._set_sda(True)
                if self.stretch_forever and st == "addr" and ok:
                    self.scl_hold = True
                stretch = self.stretch
            elif self.n == 9:                            # end of ACK slot
                self._set_sda(False)
                if not self.acking:
                    self.state = "wait"                  # NACKed: ignore until S/P
                elif st == "addr" and self.rw:
                    self.state = "read"
                    self.n = 0
                    self._load_read()
                    self._set_sda(self._tx_bit() == 0)
                    self.n = 0
                else:
                    self.state = "write"
                    self.n, self.sh = 0, 0
                if self.stretch_on == "all":
                    stretch = self.stretch
            elif self.stretch_on == "all":
                stretch = self.stretch
        elif st == "read":
            if self.n < 8:
                self._set_sda(self._tx_bit() == 0)
            elif self.n == 8:                            # master's ACK slot: release
                self._set_sda(False)
                stretch = self.stretch
            elif self.n == 9:
                self.events.append(("R", self.txb, self.master_ack))
                if self.master_ack:
                    self.n = 0
                    self._load_read()
                    self._set_sda(self._tx_bit() == 0)
                else:
                    self.state = "wait"
                    self._set_sda(False)
                if self.stretch_on == "all":
                    stretch = self.stretch
            if self.stretch_on == "all" and self.n < 8:
                stretch = self.stretch
        if stretch and self.scl_hold is not True:
            self.scl_hold = stretch

    def _load_read(self):
        self.txb = self.mem[self.ptr & 0xFF]
        self.ptr = (self.ptr + 1) & 0xFF

    # -------------------------------------------------------------- results
    def release(self):
        """Stop any infinite clock stretch."""
        self.scl_hold = 0
        self.stretch_forever = False


class I2cMasterBfm(object):
    """I2C master BFM (open drain, honours clock stretching) for testing target firmware.

        m = I2cMasterBfm(sda=0, scl=1, half=125)       # 200 kHz at 50 MHz
        m.write(0x42, [1, 2]); m.read(0x42, 3); m.write_read(0x42, [0], 2)
        m.results -> one entry per transaction: {"acks": [...], "data": [...]}
    """

    def __init__(self, sda, scl, half=125, hold=None):
        self.sda, self.scl = sda, scl
        self.half = half
        self.hold = max(1, half // 4) if hold is None else hold
        self.oe = 0
        self.out = 0
        self.levels = (1 << sda) | (1 << scl)
        self.queue = []
        self.results = []
        self.stretched = 0
        self._busy = False
        self._gen = self._proc()

    def write(self, addr, data):
        self.queue.append([("S",), ("W", addr << 1)] + [("W", b) for b in data] + [("P",)])

    def read(self, addr, n):
        self.queue.append([("S",), ("W", (addr << 1) | 1)] +
                          [("R", i == n - 1) for i in range(n)] + [("P",)])

    def write_read(self, addr, wdata, n):
        self.queue.append([("S",), ("W", addr << 1)] + [("W", b) for b in wdata] +
                          [("S",), ("W", (addr << 1) | 1)] +
                          [("R", i == n - 1) for i in range(n)] + [("P",)])

    @property
    def busy(self):
        return bool(self.queue) or self._busy

    def _lvl(self, pin):
        return (self.levels >> pin) & 1

    def _set(self, pin, low):
        m = 1 << pin
        self.oe = (self.oe | m) if low else (self.oe & ~m)

    def _wait(self, n):
        for _ in range(n):
            yield

    def _scl_high(self):
        self._set(self.scl, False)
        yield
        while not self._lvl(self.scl):          # clock stretching
            self.stretched += 1
            yield

    def _bit(self, b):
        """SCL is low on entry and on exit. Returns the sampled SDA."""
        yield from self._wait(self.hold)
        self._set(self.sda, not b)
        yield from self._wait(self.half - self.hold)
        yield from self._scl_high()
        yield from self._wait(self.half // 2)
        v = self._lvl(self.sda)
        yield from self._wait(self.half - self.half // 2)
        self._set(self.scl, True)
        self._last = v

    def _proc(self):
        while True:
            if not self.queue:
                yield
                continue
            self._busy = True
            ops = self.queue.pop(0)
            res = {"acks": [], "data": []}
            started = False
            for op in ops:
                if op[0] == "S":
                    if started:                      # repeated START: SDA high, SCL high
                        yield from self._wait(self.hold)
                        self._set(self.sda, False)
                        yield from self._wait(self.half)
                        yield from self._scl_high()
                        yield from self._wait(self.half)
                    self._set(self.sda, True)        # SDA low while SCL high
                    yield from self._wait(self.half)
                    self._set(self.scl, True)
                    started = True
                elif op[0] == "W":
                    for i in range(7, -1, -1):
                        yield from self._bit((op[1] >> i) & 1)
                    yield from self._bit(1)
                    res["acks"].append(self._last == 0)
                    if self._last:                   # NACK: stop here
                        break
                elif op[0] == "R":
                    v = 0
                    for _ in range(8):
                        yield from self._bit(1)
                        v = (v << 1) | self._last
                    res["data"].append(v)
                    yield from self._bit(1 if op[1] else 0)
            # STOP
            yield from self._wait(self.hold)
            self._set(self.sda, True)
            yield from self._wait(self.half)
            yield from self._scl_high()
            yield from self._wait(self.half)
            self._set(self.sda, False)
            yield from self._wait(2 * self.half)
            self.results.append(res)
            self._busy = False

    def tick(self, lv):
        self.levels = lv
        next(self._gen)
