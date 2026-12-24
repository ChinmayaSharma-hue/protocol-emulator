"""UART peer bus-functional model (one clock per tick()).

    peer = UartPeer(tx_pin=16, rx_pin=8, bit_cycles=50e6/115200, data_bits=8,
                    parity="N", stop_bits=1)
    peer.send(b"hi")                         # drive frames on tx_pin (-> chip RX)
    peer.send([0x55], frame_error=True)      # error injection
    peer.received -> [(value, fe, pe), ...]  # frames decoded from rx_pin (chip TX)

``bit_cycles`` is a float, so a baud-rate mismatch is simply a different value
(e.g. ``nominal * 1.02``).  The receiver re-synchronises on every start bit and
samples the centre of each bit with its own bit period.
"""


def parity_bit(v, data_bits, parity):
    ones = bin(v & ((1 << data_bits) - 1)).count("1")
    if parity == "E":
        return ones & 1
    if parity == "O":
        return (ones & 1) ^ 1
    if parity == "M":
        return 1
    if parity == "S":
        return 0
    return None


class UartPeer(object):
    def __init__(self, tx_pin=None, rx_pin=None, bit_cycles=16.0, data_bits=8, parity="N",
                 stop_bits=1, rx_bit_cycles=None):
        self.tx_pin, self.rx_pin = tx_pin, rx_pin
        self.bit_cycles = float(bit_cycles)
        self.rx_bit_cycles = float(rx_bit_cycles or bit_cycles)
        self.data_bits, self.parity, self.stop_bits = data_bits, parity.upper()[0], stop_bits
        self.oe = (1 << tx_pin) if tx_pin is not None else 0
        self.out = self.oe                     # idle high
        self.now = 0
        self._segs = []                        # [(level, end_time)]
        self._t_end = 0.0
        self.received = []
        self._rx = None                        # receiver state
        self._prev_rx = 1
        self.rx_edges = 0

    # ------------------------------------------------------------------ transmit
    def frame_levels(self, v, frame_error=False, parity_error=False):
        bits = [0] + [(v >> i) & 1 for i in range(self.data_bits)]
        p = parity_bit(v, self.data_bits, self.parity)
        if p is not None:
            bits.append(p ^ int(bool(parity_error)))
        stop = 0 if frame_error else 1
        bits += [stop] + [1] * (self.stop_bits - 1)
        return bits

    def send(self, data, frame_error=False, parity_error=False, gap_bits=0.0):
        if isinstance(data, int):
            data = [data]
        t = max(self._t_end, float(self.now))
        for v in data:
            for b in self.frame_levels(v, frame_error, parity_error):
                t += self.bit_cycles
                self._segs.append((b, t))
            if frame_error:
                # put the line back to idle for a bit so the receiver can resync
                t += self.bit_cycles
                self._segs.append((1, t))
            if gap_bits:
                t += gap_bits * self.bit_cycles
                self._segs.append((1, t))
        self._t_end = t

    def send_break(self, bits):
        t = max(self._t_end, float(self.now))
        t += bits * self.bit_cycles
        self._segs.append((0, t))
        t += 2 * self.bit_cycles
        self._segs.append((1, t))
        self._t_end = t

    def glitch(self, cycles):
        """A short low pulse (shorter than half a bit) that a good receiver must reject."""
        t = max(self._t_end, float(self.now))
        self._segs.append((0, t + cycles))
        self._segs.append((1, t + cycles + 2 * self.bit_cycles))
        self._t_end = t + cycles + 2 * self.bit_cycles

    @property
    def tx_busy(self):
        return self.now < self._t_end

    # ------------------------------------------------------------------ receive
    def _rx_tick(self, lvl):
        if self._rx is None:
            if self._prev_rx == 1 and lvl == 0:
                self.rx_edges += 1
                n = 1 + self.data_bits + (0 if self.parity == "N" else 1) + self.stop_bits
                c = self.rx_bit_cycles
                self._rx = {"t0": self.now, "pts": [self.now + (k + 0.5) * c for k in range(n)],
                            "bits": []}
        else:
            st = self._rx
            if st["pts"] and self.now >= st["pts"][0]:
                st["pts"].pop(0)
                st["bits"].append(lvl)
                if not st["pts"]:
                    self._finish(st["bits"])
                    self._rx = None
        self._prev_rx = lvl

    def _finish(self, bits):
        d = self.data_bits
        v = sum(b << i for i, b in enumerate(bits[1:1 + d]))
        pe = False
        k = 1 + d
        p = parity_bit(v, d, self.parity)
        if p is not None:
            pe = bits[k] != p
            k += 1
        fe = bits[0] != 0 or any(b != 1 for b in bits[k:])
        self.received.append((v, fe, pe))

    @property
    def rx_values(self):
        return [v for v, _, _ in self.received]

    # ------------------------------------------------------------------ clock
    def tick(self, levels):
        if self.rx_pin is not None:
            self._rx_tick((levels >> self.rx_pin) & 1)
        if self.tx_pin is not None:
            while self._segs and self._segs[0][1] <= self.now:
                self._segs.pop(0)
            lvl = self._segs[0][0] if self._segs else 1
            self.out = self.oe if lvl else 0
        self.now += 1
