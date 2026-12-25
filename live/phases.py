"""Assemble a continuous-select, variable-width transfer for the agg14 link."""
from dataclasses import dataclass

from live.transactions import Transaction, _control


@dataclass(frozen=True)
class Phase:
    direction: str
    bits: int
    repeat: bool = False

    def encode(self, framed=False):
        if not isinstance(self.bits, int) or not 1 <= self.bits <= 16:
            raise ValueError('a phase word is 1..16 bits')
        if not isinstance(self.repeat, bool):
            raise ValueError('repeat selects the shared count, not an individual length')
        names = ('address', 'write', 'read', 'continue') if framed else ('duplex', 'tx', 'shared', 'rx')
        mode = names.index(self.direction)
        return (self.bits - 1) | (mode << 4) | (int(self.repeat) << 6)


def transfer(phases, words=(), *, count=1, mode=0, half=5, lsb=False, cs=0,
             route=None, skip=0, period=None, framed=False, fast=False):
    """Compile without a chip connection. TX words are integers, one for each
    transmit/duplex word, in wire order. RX words over 8 bits occupy two bytes,
    little-endian regardless of wire bit order. 'shared' receives on D0, 'rx'
    on DI. Only phases marked repeat use count; they all use the same count.
    Framed: address generates a START then writes a literal word; write checks
    ACK; read ends with NACK; continue keeps ACK between adjacent read phases.
    """
    phases = tuple(phases)
    if not 1 <= len(phases) <= 4 or not isinstance(count, int) or not 1 <= count <= 12:
        raise ValueError('expected 1..4 phases and repeat count 1..12')
    if mode not in range(4) or not 5 <= half <= 255 or cs not in (0, 1):
        raise ValueError('invalid polarity, phase, clock or chip select')
    if framed and (mode or cs or half != 5):
        raise ValueError('framed clocks use fast, not mode, half or cs')
    if fast and not framed:
        raise ValueError('use half for clocked phase lists')
    image = bytearray(16)
    source = iter(words)
    tx = rx = 0
    for i, phase in enumerate(phases):
        image[12+i] = phase.encode(framed)
        if framed:
            following = phases[i+1].direction if i+1 < len(phases) else None
            if phase.direction == 'continue' and following not in ('continue','read'):
                raise ValueError('continue requires another read')
            if phase.direction == 'read' and following not in (None,'address'):
                raise ValueError('NACK must precede STOP or repeated START')
            if phase.direction == 'address' and phase.repeat:
                raise ValueError('address issues one START per phase')
        width = (phase.bits + 7) // 8
        for _ in range(count if phase.repeat else 1):
            if phase.direction in ('tx', 'duplex', 'address', 'write'):
                word = next(source, None)
                if not isinstance(word, int) or not 0 <= word < 1 << phase.bits:
                    raise ValueError(f'phase {i} requires an unsigned {phase.bits}-bit word')
                if tx + width > 12:
                    raise ValueError('TX would overwrite phase instructions')
                image[tx:tx+width] = word.to_bytes(width, 'little')
                tx += width
            if phase.direction not in ('tx','address','write'):
                rx += width
                if rx > 16:
                    raise ValueError('RX exceeds 16 bytes')
    if any(True for _ in source):
        raise ValueError('unused TX words')
    if not 0 <= skip <= rx or (route is not None and skip == rx):
        raise ValueError('invalid result skip or empty publication')
    image[11 + len(phases)] |= 0x80
    descriptor = bytes((int(bool(fast)) << 7 | cs << 3 | int(bool(lsb)) << 2 | mode, half, count, 0))
    return Transaction(_control(False, route, period) | (32 if framed else 0), descriptor, bytes(image),
                       0x40 | skip, period or 0, rx)
