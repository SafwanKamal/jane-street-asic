"""Streaming host receiver for the six-port aggregator's framed outputs.

Wire format (``src/port_ctl.v`` framed output, ``src/wide_out.v``, matching
``deframe``/``make_chunk`` in ``test/test_agg.py``)::

    hdr0 = flow << 5 | (len - 1)        flow 0-7, len 1-32
    hdr1 = seq[7:0]
    hdr2 = seq[11:8] << 4 | flags       flags are 0 from current RTL
    payload (len bytes)
    crc16 low byte, crc16 high byte     CRC-16/CCITT-FALSE over header + payload

The wide DDR output sends exactly the same chunks, one byte per clock: the
low nibble after the rising edge and the high nibble after the falling edge.
``wide_pins_to_bytes`` turns pin samples into that byte stream. (The 6-byte
padded header in ``docs/aggregator-wide.md`` was the plan; the RTL kept the
3-byte header and this module follows the RTL.)

Dispatch keeps one 12-bit sequence counter per flow and stamps it at grant,
so chunks of a flow that is eligible on several outputs arrive spread over
those lanes, each lane in grant order, with no ordering between lanes.

Usage::

    rx = AggReceiver(window=64)
    rx.add_lane("p3")                      # framed byte output on port 3
    rx.add_lane("wide")                    # framed wide output
    rx.add_lane("p5", framed=False)        # raw output: bytes pass through
    for lane, data in capture():           # any split, any interleaving
        for event in rx.feed(lane, data):
            handle(event)                  # Data, Gap, Duplicate, Corrupt, Raw
    for event in rx.finish():              # end of capture: flush everything
        handle(event)

Each lane is an independent byte stream with its own deframer, so partial
reads are fine: ``feed`` keeps any incomplete chunk until more bytes arrive.
Ordering is shared per flow across lanes (or per ``(group, flow)`` when
lanes are added with different ``group`` keys, e.g. two chips).

Per flow the receiver keeps an absolute (unwrapped) expected sequence and a
bounded reorder buffer of at most ``window`` chunks:

* ``Data`` events come out strictly in sequence order, exactly once.
* A chunk behind the expected sequence, or already buffered, is a
  ``Duplicate`` (``conflict`` is set when its payload differs).
* A missing sequence becomes a ``Gap`` when (a) every lane that may carry
  the flow has delivered a later sequence of it (``reason="passed"``: lanes
  are FIFO, so the chunk cannot still be in flight), (b) a chunk arrives
  ``window`` or more ahead (``reason="window"``), or (c) ``flush``/``finish``
  is called (``reason="flush"``).
* Bytes that do not frame a CRC-valid chunk are reported as ``Corrupt`` with
  the lane and stream offset; the deframer hunts byte by byte for the next
  header whose CRC checks.

Limitations:

* No host scheduling and no feedback: hardware decides allocation and
  credit; this only observes.
* After damage, hunting may sit on a candidate header whose (bogus) length
  reaches past the bytes received so far, delaying the next good chunk by
  at most 36 bytes until more input arrives; ``close_lane`` resolves it.
* CRC hunting can false-lock on random data with probability about 2**-16
  per candidate offset; ``allow_flags=False`` (default) rejects headers with
  nonzero flags, which current RTL never sends, to cut that by 16x.
* The sequence counter is 12 bits, so a lane silent for more than 2047
  chunks of a flow can no longer be placed: its old chunks look like
  duplicates. Keep ``window`` well under 2048 (enforced).
* ``passed`` gaps need every candidate lane past the hole. Candidates are
  all framed lanes of the group, or ``flow_lanes[flow]`` (set it from the
  ELIG registers). A candidate lane that never carries the flow, or stops
  carrying it, holds those gaps back until it is closed with ``close_lane``,
  a chunk overflows the window, or ``flush`` is called. This never reports
  a gap for a chunk still in flight on another lane.
* The expected sequence starts at ``initial_seq`` (0 after chip reset); use
  ``expect`` with the value read from ``SEQ[f]`` when attaching mid-stream.
  A chip reset restarts sequences and needs ``reset_flow``.
"""
from dataclasses import dataclass, field

SEQ_BITS = 12
SEQ_MOD = 1 << SEQ_BITS
SEQ_HALF = SEQ_MOD >> 1
HEADER = 3
TRAILER = 2
MAX_PAYLOAD = 32


def _crc_table():
    table = []
    for byte in range(256):
        crc = byte << 8
        for _ in range(8):
            crc = (crc << 1 ^ 0x1021) if crc & 0x8000 else crc << 1
        table.append(crc & 0xFFFF)
    return table


_TABLE = _crc_table()


def crc16(data, crc=0xFFFF):
    """CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF), as ``wide_out.crc16``."""
    for byte in data:
        crc = (crc << 8 & 0xFFFF) ^ _TABLE[(crc >> 8) ^ byte]
    return crc


def make_chunk(flow, seq, payload, flags=0):
    """Encode one chunk exactly as the framed outputs send it."""
    payload = bytes(payload)
    if not 0 <= flow < 8 or not 1 <= len(payload) <= MAX_PAYLOAD or not 0 <= flags < 16:
        raise ValueError("flow 0-7, payload 1-32 bytes, flags 0-15")
    seq &= SEQ_MOD - 1
    body = bytes([flow << 5 | (len(payload) - 1), seq & 0xFF, (seq >> 8) << 4 | flags]) + payload
    crc = crc16(body)
    return body + bytes([crc & 0xFF, crc >> 8])


def wide_pins_to_bytes(samples):
    """Bytes from wide-port pin samples ``(uo_rise, uio_rise, uo_fall, uio_fall)``.

    Sample the outputs once after each rising and once after each falling
    edge. ``uo[6]`` after the rising edge marks a valid byte; data nibble
    bits [3:2] are on ``uo[5:4]`` and bits [1:0] on ``uio[5:4]``.
    """
    out = bytearray()
    for uo_r, uio_r, uo_f, uio_f in samples:
        if uo_r >> 6 & 1:
            low = (uio_r >> 4 & 3) | (uo_r >> 4 & 3) << 2
            high = (uio_f >> 4 & 3) | (uo_f >> 4 & 3) << 2
            out.append(low | high << 4)
    return bytes(out)


@dataclass(frozen=True)
class Chunk:
    """One CRC-valid chunk as parsed from a lane, before reordering."""
    lane: object
    offset: int          # byte offset of hdr0 in the lane stream
    flow: int
    seq: int             # 12-bit wire sequence
    flags: int
    payload: bytes


@dataclass(frozen=True)
class Data:
    """In-order payload for a flow; ``seq`` is the 12-bit wire value."""
    group: object
    flow: int
    seq: int
    payload: bytes
    lane: object


@dataclass(frozen=True)
class Gap:
    """``count`` sequences from ``first_seq`` (12-bit, wrapping) were skipped."""
    group: object
    flow: int
    first_seq: int
    count: int
    reason: str          # "passed", "window" or "flush"


@dataclass(frozen=True)
class Duplicate:
    group: object
    flow: int
    seq: int
    lane: object
    conflict: bool       # same sequence, different payload


@dataclass(frozen=True)
class Corrupt:
    """``length`` bytes at ``offset`` on ``lane`` were not part of a valid chunk."""
    lane: object
    offset: int
    length: int
    reason: str          # "crc" (hunted past) or "truncated" (cut at close)


@dataclass(frozen=True)
class Raw:
    """Bytes from a raw (unframed) output, passed through in order."""
    lane: object
    offset: int
    data: bytes


class LaneDeframer:
    """Byte-stream deframer for one physical lane, with CRC hunting.

    ``feed`` accepts any split of the stream and returns ``Chunk`` and
    ``Corrupt`` items in stream order. Discarded bytes are reported as one
    ``Corrupt`` when the next valid chunk is found or at ``close``.
    """

    def __init__(self, lane=None, *, allow_flags=False):
        self.lane = lane
        self.allow_flags = allow_flags
        self.buf = bytearray()
        self.offset = 0          # stream offset of buf[0]
        self.bad_start = None    # stream offset of the first unframed byte
        self.chunks = 0
        self.discarded = 0

    def _skip(self):
        if self.bad_start is None:
            self.bad_start = self.offset
        del self.buf[0]
        self.offset += 1
        self.discarded += 1

    def _report(self, out, reason):
        if self.bad_start is not None:
            out.append(Corrupt(self.lane, self.bad_start, self.offset - self.bad_start, reason))
            self.bad_start = None

    def feed(self, data):
        self.buf += data
        return self._hunt(final=False)

    def _hunt(self, final):
        out = []
        buf = self.buf
        while len(buf) >= HEADER:
            h0, h1, h2 = buf[0], buf[1], buf[2]
            if h2 & 0x0F and not self.allow_flags:
                self._skip()
                continue
            end = HEADER + (h0 & 31) + 1
            if len(buf) < end + TRAILER:
                if not final:
                    break
                self._skip()             # no more bytes: this header cannot frame
                continue
            if crc16(buf[:end]) != buf[end] | buf[end + 1] << 8:
                self._skip()
                continue
            self._report(out, "crc")
            out.append(Chunk(self.lane, self.offset, h0 >> 5, h1 | (h2 >> 4) << 8,
                             h2 & 0x0F, bytes(buf[HEADER:end])))
            del buf[:end + TRAILER]
            self.offset += end + TRAILER
            self.chunks += 1
        return out

    def close(self):
        """End of stream: report leftover bytes, which can never frame."""
        out = self._hunt(final=True)
        if self.buf:
            if self.bad_start is None:
                self.bad_start = self.offset
            self.offset += len(self.buf)
            self.discarded += len(self.buf)
            self.buf.clear()
            self._report(out, "truncated")
        else:
            self._report(out, "crc")
        return out


@dataclass
class _Flow:
    expected: int                                 # absolute next sequence
    pending: dict = field(default_factory=dict)   # absolute seq -> Chunk
    marks: dict = field(default_factory=dict)     # lane -> highest absolute seq


class FlowReorderer:
    """Bounded reorder and dedup of chunks per ``(group, flow)``.

    Sequences are unwrapped to absolute integers around the expected value:
    a 12-bit distance below 2048 is ahead, otherwise behind.
    """

    def __init__(self, *, window=64, initial_seq=0, flow_lanes=None):
        if not 1 <= window < SEQ_HALF:
            raise ValueError(f"window must be 1..{SEQ_HALF - 1}")
        self.window = window
        self.initial_seq = initial_seq & (SEQ_MOD - 1)
        self.flow_lanes = {k: frozenset(v) for k, v in (flow_lanes or {}).items()}
        self.flows = {}
        self.closed = set()
        self.groups = {}         # group -> framed lanes registered with add_lane

    def add_lane(self, lane, group=0):
        self.groups.setdefault(group, set()).add(lane)

    def _flow(self, key):
        if key not in self.flows:
            self.flows[key] = _Flow(self.initial_seq)
        return self.flows[key]

    def expect(self, group, flow, seq):
        """Set the next expected 12-bit sequence, dropping buffered state."""
        self.flows[(group, flow)] = _Flow(seq & (SEQ_MOD - 1))

    reset_flow = expect

    def _unwrap(self, st, seq):
        d = (seq - st.expected) & (SEQ_MOD - 1)
        return st.expected + d - (SEQ_MOD if d >= SEQ_HALF else 0)

    def _lanes(self, key, st):
        lanes = self.flow_lanes.get(key, self.flow_lanes.get(key[1]))
        if lanes is None:
            lanes = self.groups.get(key[0], st.marks)
        return set(lanes)

    def push(self, group, chunk):
        key = (group, chunk.flow)
        st = self._flow(key)
        out = []
        a = self._unwrap(st, chunk.seq)
        if a < st.expected or a in st.pending:
            prior = st.pending.get(a)
            out.append(Duplicate(group, chunk.flow, chunk.seq, chunk.lane,
                                 prior is not None and prior.payload != chunk.payload))
            return out
        if st.marks.get(chunk.lane, -1) < a:
            st.marks[chunk.lane] = a
        st.pending[a] = chunk
        if a - st.expected >= self.window:
            self._advance(key, st, a - self.window + 1, "window", out)
        self._settle(key, st, out)
        return out

    def _advance(self, key, st, upto, reason, out):
        """Move ``expected`` to ``upto``, delivering buffered and gapping the rest."""
        while st.expected < upto:
            if st.expected in st.pending:
                self._deliver(key, st, out)
                continue
            first = st.expected
            nxt = min((s for s in st.pending if s > first), default=upto)
            stop = min(nxt, upto)
            out.append(Gap(key[0], key[1], first & (SEQ_MOD - 1), stop - first, reason))
            st.expected = stop

    def _deliver(self, key, st, out):
        c = st.pending.pop(st.expected)
        out.append(Data(key[0], key[1], c.seq, c.payload, c.lane))
        st.expected += 1

    def _settle(self, key, st, out):
        while True:
            while st.expected in st.pending:
                self._deliver(key, st, out)
            if not st.pending:
                return
            lanes = self._lanes(key, st) - self.closed
            # Lanes are FIFO: once every lane is past a sequence it is lost.
            passed = min((st.marks.get(l, -1) for l in lanes), default=None)
            if passed is None:
                passed = max(st.pending)       # every lane closed
            if passed <= st.expected:
                return
            nxt = min(st.pending)
            self._advance(key, st, min(nxt, passed), "passed", out)
            if st.expected not in st.pending:
                return

    def close_lane(self, lane):
        """The lane will deliver nothing more; re-check gaps on every flow."""
        self.closed.add(lane)
        out = []
        for key, st in self.flows.items():
            self._settle(key, st, out)
        return out

    def flush(self, group=None, flow=None):
        """Deliver everything buffered, reporting the holes as gaps."""
        out = []
        for key, st in self.flows.items():
            if (group is None or key[0] == group) and (flow is None or key[1] == flow):
                if st.pending:
                    self._advance(key, st, max(st.pending) + 1, "flush", out)
        return out


class AggReceiver:
    """Lanes (framed or raw) feeding shared per-flow reordering."""

    def __init__(self, *, window=64, initial_seq=0, flow_lanes=None, allow_flags=False):
        self.order = FlowReorderer(window=window, initial_seq=initial_seq,
                                   flow_lanes=flow_lanes)
        self.allow_flags = allow_flags
        self.lanes = {}          # lane -> (deframer or None, group)
        self.raw_offset = {}

    def add_lane(self, lane, *, framed=True, group=0):
        if lane in self.lanes:
            raise ValueError(f"lane {lane!r} already added")
        deframer = LaneDeframer(lane, allow_flags=self.allow_flags) if framed else None
        self.lanes[lane] = (deframer, group)
        if framed:
            self.order.add_lane(lane, group)
        self.raw_offset[lane] = 0

    def feed(self, lane, data):
        """Feed bytes read from ``lane``; returns events in delivery order."""
        if lane not in self.lanes:
            raise KeyError(f"unknown lane {lane!r}")
        if lane in self.order.closed:
            raise ValueError(f"lane {lane!r} is closed")
        deframer, group = self.lanes[lane]
        data = bytes(data)
        if deframer is None:
            if not data:
                return []
            start = self.raw_offset[lane]
            self.raw_offset[lane] += len(data)
            return [Raw(lane, start, data)]
        out = []
        for item in deframer.feed(data):
            out.extend(self.order.push(group, item) if isinstance(item, Chunk) else [item])
        return out

    def close_lane(self, lane):
        deframer, _ = self.lanes[lane]
        out = deframer.close() if deframer else []
        return out + self.order.close_lane(lane)

    def flush(self, group=None, flow=None):
        return self.order.flush(group, flow)

    def expect(self, flow, seq, group=0):
        self.order.expect(group, flow, seq)

    def reset_flow(self, flow, seq=0, group=0):
        self.order.reset_flow(group, flow, seq)

    def finish(self):
        """Close every lane and flush every flow."""
        out = []
        for lane in self.lanes:
            if lane not in self.order.closed:
                out += self.close_lane(lane)
        return out + self.flush()


def reassemble(events):
    """Join ``Data`` payloads per ``(group, flow)``; a convenience for tests."""
    flows = {}
    for e in events:
        if isinstance(e, Data):
            flows[(e.group, e.flow)] = flows.get((e.group, e.flow), b"") + e.payload
    return flows


__all__ = ["AggReceiver", "Chunk", "Corrupt", "Data", "Duplicate", "FlowReorderer", "Gap",
           "LaneDeframer", "Raw", "crc16", "make_chunk", "reassemble", "wide_pins_to_bytes"]
