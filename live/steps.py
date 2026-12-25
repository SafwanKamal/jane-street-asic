"""One-byte transaction instructions. Code and literal data share TX[0:16]."""
from live.transactions import Transaction, _control

END, FAIL, EMIT, SELECT, DESELECT, EVEN, INVERT, SEND = range(8)
D0, CLK, DI, LSB = range(4)


def _field(value, limit):
    if not isinstance(value, int) or not 0 <= value <= limit:
        raise ValueError(f'expected integer 0..{limit}, got {value!r}')
    return value


def drive(enable, value=0):
    return 0x10 | _field(enable, 3) << 2 | _field(value, 3)


def delay(clocks):
    for op, unit in ((0x20, 1), (0x30, 32), (0x40, 2048)):
        if 0 < clocks <= 16 * unit and clocks % unit == 0:
            return op + _field(clocks // unit - 1, 15)
    raise ValueError('delay requires 1..16 units of 1, 32 or 2048 cycles')


def wait(source, value, *, short=False):
    return 0x50 | _field(source, 3) | _field(value, 1) << 2 | int(bool(short)) << 3


def sample(source):
    return 0x60 | _field(source, 3)


def when(source, value):
    """Execute the next instruction only if the selected level matches."""
    return 0x70 | _field(source, 3) | _field(value, 1) << 2


def loop(address):
    return 0x80 | _field(address, 15)


def call(address):
    return 0x90 | _field(address, 15)


def exchange(source, *, release=False):
    return 0xa0 | _field(source, 3) | int(bool(release)) << 3


def groups(n):
    """Set NEXT loop count to 8*n; subsequent loops default to 8."""
    return 0xc0 | _field(n - 1, 15)


def load(address):
    return 0xd0 | _field(address, 15)


def program(code, size, *, open_drain=False, half=10, native=None, route=None, period=None, skip=0):
    """Return ordinary UART writes. For CALL, the native descriptor supplies
    rate, mode and lengths; insert its TX data into the code image explicitly.
    """
    code = bytes(code)
    if not 1 <= len(code) <= 16 or not 0 <= skip <= size <= 16:
        raise ValueError('invalid code or result length')
    if native is not None:
        if native.control not in (0x80, 0xa0):
            raise ValueError('CALL requires a one-shot controller descriptor')
        open_drain = bool(native.control & 0x20)
        descriptor = native.descriptor
    else:
        descriptor = bytes((0x70, _field(half, 255), 0, 0))
    control = _control(False, route, period) | (32 if open_drain else 0)
    # Always replace all 16 bytes: no stale executable tail after a short load.
    return Transaction(control, descriptor, code.ljust(16, b'\x01'), 128 | skip, period or 0, size)


def shift_byte(value, **opts):
    """Clock a mode-0 byte using primitives only (no native transfer)."""
    return program([drive(3), load(7), SELECT, exchange(DI), loop(3), DESELECT, END, value], 1, **opts)


def probe_address(address, **opts):
    """Single-controller I²C address write on an initially idle bus. Capture
    the echoed address, wait out clock stretch, STOP on both ACK and NACK.
    """
    return program([load(15), drive(1), delay(64), exchange(D0), loop(3),
                    exchange(D0, release=True), drive(3), delay(96), drive(1),
                    wait(CLK, 1), delay(64), drive(0), when(LSB, 1), FAIL, END,
                    _field(address, 127) << 1], 1, open_drain=True, half=100, **opts)


def dht22():
    """One AM2302-style single-wire read; allow >=2 seconds between requests.
    The slot does the wire timing. Check the returned bytes before using them.
    """
    return program([drive(1), delay(30720), delay(30720), drive(0),
                    wait(D0, 1), wait(D0, 0), wait(D0, 1), wait(D0, 0),
                    groups(5), wait(D0, 1), delay(2048), sample(D0),
                    wait(D0, 0), loop(9), wait(D0, 1), END], 5, open_drain=True)


def decode_dht22(data):
    """Return humidity in %RH and temperature in °C after host validation."""
    if len(data) != 5 or (sum(data[:4]) & 255) != data[4]:
        raise ValueError('bad humidity sensor frame length or checksum')
    humidity = int.from_bytes(data[:2], 'big')
    temperature = int.from_bytes(data[2:4], 'big')
    magnitude = temperature & 0x7fff
    if humidity > 1000 or magnitude > (400 if temperature & 0x8000 else 800):
        raise ValueError('humidity sensor reading outside measurement range')
    return humidity / 10, magnitude / (-10 if temperature & 0x8000 else 10)


def reply(**opts):
    """After external synchronization, invert one even-parity pulse-coded byte.
    Not a 1-Wire device stack: no reset, presence, address or ROM command.
    """
    return program([wait(D0, 1), wait(D0, 0), delay(160), sample(D0), loop(0),
                    EVEN, INVERT, wait(D0, 1), wait(D0, 0), SEND, delay(352),
                    drive(0), loop(7), END], 1, open_drain=True, **opts)
