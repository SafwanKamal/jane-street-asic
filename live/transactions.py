"""Transaction descriptors. The same writes drive AggHost or simulation."""
from dataclasses import dataclass, replace


@dataclass(frozen=True)
class Transaction:
    control: int
    descriptor: bytes
    data: bytes
    skip: int
    period: int
    result_size: int

    def writes(self):
        """Writes for a quiescent slot. Configure inactive CS high before connecting devices."""
        yield 0x30, b'\0'
        yield 0x35, b'\x02'
        yield 0x31, self.descriptor
        yield 0xf4, bytes((self.skip, self.period))
        for offset in range(0, len(self.data), 8):
            yield 0xf7, bytes((offset >> 3,))
            yield 0xf8, self.data[offset:offset + 8]
        yield 0x30, bytes((self.control,))

    def listen(self, host, *, ethernet=False, gpio=False):
        """Execute this preloaded controller operation on validated MAC RX or UI4 rise.

        No data from the packet is executed. At most one extra request can wait.
        The caller must opt in to the event source and separately configure the
        MAC, publication queue and output route. STOP is command 4, release 0x30=0.
        """
        if not isinstance(ethernet, bool) or not isinstance(gpio, bool) or not (ethernet or gpio):
            raise ValueError('select ethernet and/or gpio')
        if self.control & 0x50:
            raise ValueError('use a one-shot controller descriptor without a polling period')
        mask = int(ethernet) | int(gpio) << 1
        if ethernet and host.read(0x16, 1)[0] & 0xa0 != 0xa0:
            raise RuntimeError('enable Ethernet receive first')
        replace(self, control=self.control | 0x10).arm(host, _events=mask)
        host.write(0x35, [1])
        if not host.read(0xef, 1)[0] & 0x80:
            raise RuntimeError('event listener not armed; inspect slot status')

    def arm(self, host, *, _events=0):
        if host.read(0x36, 1)[0] & 0xc8:
            raise RuntimeError('release the previous slot before arming')
        # AGG1 is shared with earlier silicon. Never issue START in event
        # mode unless the mask sticks: older chips would loop continuously.
        if host.read(0xee, 1)[0] != _events:
            host.write(0xee, [_events])
            if host.read(0xee, 1)[0] != _events:
                raise RuntimeError('event selection not supported by this revision')
        scripted = bool(self.skip & 0xc0)
        if scripted or not self.control & 0x20:
            # Do not take over another port's extension or let CS fall
            # when the caller releases the transaction slot.
            ext = host.read(6, 4)
            if any(owner & 7 != 7 for owner in ext) or host.read(0x2a, 1)[0] & 1:
                raise RuntimeError('extension or wide output already active')
            if not self.control & 0x20 and (self.descriptor[0] & 8 or self.control & 0x40):
                cfg4, cfg5 = host.read(4, 2)
                if cfg4 & 0x60 or host.read(0x15, 1)[0]:
                    raise RuntimeError('port 5 not available')
                host.write(5, [cfg5 | 1])
            host.write(7, [ext[1] | 0x20])
        for addr, data in self.writes():
            host.write(addr, data)
            # Older AGG1 chips mask unsupported mode bits. Never arm a
            # native transfer with bytecode or a phase list as its payload.
            if scripted and addr == 0xf4 and host.read(0xf4, 1)[0] != self.skip:
                raise RuntimeError('transaction programs not supported by this revision')
        if _events and host.read(0xee, 1)[0] != _events:
            raise RuntimeError('event selection lost while arming; START not issued')
        if host.read(0x30, 1)[0] != self.control or host.read(0x36, 1)[0] & 16:
            raise RuntimeError('slot or pins unavailable; check extension ownership, wide output and stream role')

    def run(self, host, polls=128):
        """One controller transfer. For autonomous polling use arm + START instead."""
        if self.control & 0x50:
            raise ValueError('run needs a one-shot controller')
        self.arm(host)
        host.write(0x35, b'\x01')
        for _ in range(polls):
            status = host.read(0x36, 1)[0]
            if status & 0x10:
                raise RuntimeError('slot rejected command')
            if (status & 0x60) == 0x20:
                # RX and count survive release. Never abort merely because
                # a poll limit elapsed; leave that decision to the caller.
                host.write(0x30, [0])
                if status & 7:
                    raise IOError(f'transaction failure {status & 7}')
                if host.read(0x37, 1)[0] != self.result_size:
                    raise IOError('unexpected transfer length')
                data = bytearray()
                for n in range(0, self.result_size, 8):
                    host.write(0xf7, bytes((n >> 3,)))
                    data.extend(host.read(0xf8, min(8, self.result_size - n)))
                return bytes(data)
        raise TimeoutError('slot still busy; inspect the bus or queue before aborting')


def _control(target, route, period):
    if route is not None and not 0 <= route < 6:
        raise ValueError('invalid result queue')
    if period is not None and not 0 <= period <= 255:
        raise ValueError('period is an 8-bit count in units of 256 clocks')
    if target and (route is not None or period is not None):
        raise ValueError('target mode does not support polling or publication')
    return 0x80 | (0x40 if target else 0) | (0x10 if period is not None else 0) | (0 if route is None else 8 | route)


def spi(data, *, mode=0, bits=8, lsb=False, half=10, cs=0, target=False, route=None, skip=0, period=None):
    """Full-duplex, 1..16-bit words. Wide words use little-endian byte pairs."""
    data = bytes(data)
    if not (1 <= len(data) <= 16 and 1 <= bits <= 16 and mode in range(4) and cs in (0, 1)):
        raise ValueError('SPI descriptor')
    if (bits > 8 and len(data) % 2) or not 6 <= half <= 255 or not 0 <= skip <= len(data):
        raise ValueError('SPI timing, prefix or word alignment')
    if target and cs:
        raise ValueError('target has one CS input')
    cfg = (bits - 1) << 4 | cs << 3 | int(lsb) << 2 | mode
    n = len(data) // (2 if bits > 8 else 1)
    return Transaction(_control(target, route, period), bytes((cfg, half, n, 0)), data, skip, period or 0, len(data))


def i2c(address, write=b'', read=0, *, fast=False, target=False, route=None, period=None):
    """7-bit address. A combined write/read keeps ownership through repeated START."""
    data = bytes(write)
    if not (0 <= address < 128 and len(data) <= 16 and 0 <= read <= 16):
        raise ValueError('I2C descriptor')
    if target and read:
        raise ValueError('target read length determined by external controller')
    if target:
        data = data.ljust(16, b'\0')
    cfg = bytes((128 if fast else 0, address, len(data), read))
    return Transaction(_control(target, route, period) | 32, cfg, data, 0, period or 0, read)
