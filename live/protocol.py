"""Stop-and-wait USB link and pin-level trace decoding (no vendor dependencies)."""
from binascii import crc_hqx
from dataclasses import dataclass
import struct

BAUD = 1_000_000
HZ = 50_000_000
SEED = bytes.fromhex("12 b7 00 e9 45 cd 83 55 1e ff a5 64 39 77 5a 80")
ERRORS = {1: "CRC mismatch", 2: "invalid command or length", 3: "route active",
          4: "start rejected", 5: "watchdog expired", 6: "no complete 8-tick UART capture"}


def packet(tag, cmd, payload=b""):
    if len(payload) > 64:
        raise ValueError("maximum 64 request bytes")
    body = bytes((tag, cmd, len(payload))) + bytes(payload)
    return b"\xa5\x5a" + body + struct.pack("<H", crc_hqx(body, 0xffff))


class Reject(RuntimeError):
    def __init__(self, code):
        self.code = code
        super().__init__(ERRORS.get(code, f"unknown status {code}"))


def parse(raw, tag):
    if (len(raw) < 7 or raw[:2] != b"\x5a\xa5" or raw[2] != tag
            or raw[4] > 240 or len(raw) != raw[4] + 7):
        raise ValueError("response framing, length or tag mismatch")
    if crc_hqx(raw[2:-2], 0xffff) != int.from_bytes(raw[-2:], "little"):
        raise ValueError("response CRC mismatch")
    if raw[3]:
        raise Reject(raw[3])
    return raw[5:-2]


@dataclass(frozen=True)
class Status:
    clock: int
    sent: int
    received: int
    errors: int
    gaps: int
    max_gap: int
    link_errors: int
    elapsed: int
    samples: int
    fifo: int
    accepted: int
    transmitted: int
    diagnostics: int
    generation: int
    flags: int

    @property
    def peak(self):
        return self.fifo >> 4

    @property
    def background(self):
        return bool(self.flags & 2)

    def mbps(self, prior):
        ticks = (self.clock - prior.clock) & 0xffffffff
        if not ticks:
            raise ValueError("empty measurement interval")
        return ((self.received - prior.received) & 0xffffffff) * 8 * HZ / ticks / 1e6


class Client:
    def __init__(self, transport):
        self.transport = transport
        self.tag = 0

    def command(self, cmd, data=b"", *, bad_crc=False):
        self.tag = (self.tag + 1) & 255
        request = packet(self.tag, cmd, data)
        if bad_crc:
            request = request[:-1] + bytes([request[-1] ^ 1])
        return parse(self.transport.exchange(request), self.tag)

    def identify(self):
        if self.command(0) != b"JSF1":
            raise ValueError("wrong bridge firmware")

    def reset(self):
        self.command(1)

    def load(self, engine, program):
        if engine not in range(4) or not 2 <= len(program) <= 64 or len(program) % 2:
            raise ValueError("expected engine 0..3 and 1..32 complete instruction words")
        self.command(engine + 2, program)

    def start(self, seed=SEED):
        if len(seed) != 16:
            raise ValueError("expected a 16-byte seed")
        self.command(6, seed)

    def stop(self):
        self.command(7)

    def status(self):
        return Status(*struct.unpack("<IIIIIHHIH6B", self.command(10)))

    def run(self, data, *, fault=False):
        if not 1 <= len(data) <= 64:
            raise ValueError("expected 1..64 input bytes")
        self.command(9 if fault else 8, data)
        return self.status()

    def trace(self, status):
        if status.flags & 8:
            raise ValueError("trace exceeded 8192 clocks, try a shorter payload")
        trace = bytearray()
        while len(trace) < status.samples:
            n = min(240, status.samples - len(trace))
            part = self.command(11, struct.pack("<HB", len(trace), n))
            if len(part) != n:
                raise ValueError("truncated capture")
            trace.extend(part)
        return bytes(trace)
