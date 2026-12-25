"""Independent decoders for the four drawn agg9b held-out digital profiles.

decode(index, samples) turns a captured pin trace back into the bytes it
carries, without being told what to expect. samples holds one integer in
[0, 7] per 20 ns core tick (50 MHz); bit n of each sample is pin n. Each
profile reads only its own pins and raises TraceError on the shape and timing
violations listed below. Validly encoded wrong data needs a payload comparison.

Timing, in 20 ns ticks:

0  DShot150, normal (non-inverted, unidirectional), pin 0, idle low.
   Bit pitch 1 / 150 kbit/s = 6.667 us = 333.3 ticks; T0H = 2.5 us = 125
   ticks, T1H = 5.0 us = 250 ticks. A clocked generator cannot hit 333.3
   exactly, so the pitch may be 323..344 ticks (+-3 %), and up to BYTE_GAP
   ticks longer between bit 7 and bit 8. High times may be +-10 ticks
   (+-200 ns); receivers split 0 from 1 near the 187-tick midpoint, so 0 and 1
   windows stay 105 ticks apart. A frame is 16 bits MSB-first: 11 throttle
   bits, the telemetry bit and the XOR checksum of the three upper nibbles,
   which must agree. The last bit slot must be observed to its end.

1  74HC595, pin 0 SER, pin 1 SRCLK, pin 2 RCLK; both clocks idle low.
   Bits shift on SRCLK rise, MSB-first; one byte is latched per RCLK rise.
   Digital acceptance windows for this trial (not an electrical guarantee
   for a particular vendor or voltage): SER stable for 2 ticks
   before and 1 tick after each SRCLK rise, every clock high and low phase at
   least 2 ticks, and RCLK rising at least 2 ticks after the last SRCLK rise.
   Exactly 8 SRCLK rises precede each latch, none while RCLK is high, and SER
   changes at most once per bit. A latch separates the return to idle from
   setup of the first bit of the next word.

2  MIDI DIN logic level, pin 0, idle high. 31250 baud = 32 us = 1600 ticks
   per bit, 8N1, LSB-first. MIDI 1.0 allows +-1 % baud, so the edge closing
   bit k of a frame must lie within k * 16 + 2 ticks of k * 1600 after the
   start edge (two ticks of sampling slack), and no other edge may occur in
   the frame. Idle marks of any length may separate frames. Exactly six
   bytes: a full-status Note On then Note Off on the same channel and note.

3  TM1638 key-scan response, pin 0 CLK from the device under test (idle high),
   pin 1 DIO from the simulated TM1638; pin 2 unused. TM1638 limits: CLK at
   most 1 MHz (50 ticks per period), each phase at least 400 ns (20 ticks),
   DIO setup and hold 100 ns (5 ticks). DIO may change only while CLK is low,
   once per low phase, and at least 5 ticks before the rise that samples it;
   after the last rise it may change again once 5 ticks of hold have passed.
   Exactly 32 rises, LSB-first, four bytes. The command phase and open-drain
   electrical behaviour are out of scope.
"""

TICK_NS = 20

DSHOT_PITCH = (323, 344)
DSHOT_BYTE_GAP = 8
DSHOT_HIGH = ((115, 135), (240, 260))  # (T0H, T1H)

HC595_SETUP = 2
HC595_HOLD = 1
HC595_PULSE = 2
HC595_LATCH_SETUP = 2

MIDI_BIT = 1600
MIDI_NOTE_ON = 0x90
MIDI_NOTE_OFF = 0x80

TM_PERIOD = 50
TM_PHASE = 20
TM_SETUP = 5
TM_HOLD = 5
TM_RISES = 32


class TraceError(ValueError):
    """The trace does not carry a valid, complete transfer."""


def _pin(samples, bit):
    return [(sample >> bit) & 1 for sample in samples]


def _edges(level):
    """Indices where the pin first shows a new level."""
    return [i for i in range(1, len(level)) if level[i] != level[i - 1]]


def _dshot(samples):
    line = _pin(samples, 0)
    if line[0] or line[-1]:
        raise TraceError("DShot line not idle low at both ends")
    edges = _edges(line)
    rises, falls = edges[0::2], edges[1::2]
    if len(rises) != 16:
        raise TraceError(f"DShot frame has {len(rises)} pulses, not 16")
    value = 0
    for i, (rise, fall) in enumerate(zip(rises, falls)):
        high = fall - rise
        for bit, (low, top) in enumerate(DSHOT_HIGH):
            if low <= high <= top:
                break
        else:
            raise TraceError(f"DShot bit {i} high for {high} ticks")
        end = rises[i + 1] if i < 15 else len(line)
        low, top = DSHOT_PITCH
        if i == 7:
            top += DSHOT_BYTE_GAP
        if end - rise < low or (i < 15 and end - rise > top):
            raise TraceError(f"DShot bit {i} pitch {end - rise} ticks")
        value = value << 1 | bit
    data = value >> 4
    if (data ^ data >> 4 ^ data >> 8) & 0xF != value & 0xF:
        raise TraceError("DShot checksum mismatch")
    return value.to_bytes(2, "big")


def _hc595(samples):
    ser, clock, latch = (_pin(samples, bit) for bit in range(3))
    if clock[0] or latch[0] or clock[-1] or latch[-1]:
        raise TraceError("74HC595 clocks not idle low at both ends")
    for name, line in (("SRCLK", clock), ("RCLK", latch)):
        edges = _edges(line)
        for a, b in zip(edges, edges[1:]):
            if b - a < HC595_PULSE:
                raise TraceError(f"{name} phase of {b - a} ticks at {a}")
    shifts = set(_edges(clock)[0::2])
    latches = set(_edges(latch)[0::2])
    changes = _edges(ser)
    out, bits, last = [], [], None
    for tick in sorted(shifts | latches):
        if tick in latches:
            if tick in shifts:
                raise TraceError(f"SRCLK and RCLK rise together at {tick}")
            if len(bits) != 8:
                raise TraceError(f"latch at {tick} after {len(bits)} bits")
            if tick - last < HC595_LATCH_SETUP:
                raise TraceError(f"RCLK rise {tick - last} ticks after SRCLK")
            if sum(1 for c in changes if last < c <= tick) > 1:
                raise TraceError(f'SER glitches before latch at {tick}')
            out.append(sum(bit << (7 - i) for i, bit in enumerate(bits)))
            # RCLK is a word boundary, not part of the next shift period.
            last = tick
            bits = []
            continue
        if latch[tick]:
            raise TraceError(f"SRCLK rises at {tick} while RCLK is high")
        if tick - HC595_SETUP < 0 or tick + HC595_HOLD >= len(ser):
            raise TraceError(f"SRCLK rise at {tick} outside the trace window")
        window = ser[tick - HC595_SETUP:tick + HC595_HOLD + 1]
        if min(window) != max(window):
            raise TraceError(f"SER setup or hold violated at {tick}")
        if sum(1 for c in changes if (last or 0) < c <= tick) > 1:
            raise TraceError(f"SER glitches before SRCLK rise at {tick}")
        bits.append(ser[tick])
        if len(bits) > 8:
            raise TraceError(f"ninth SRCLK rise at {tick} before a latch")
        last = tick
    if bits:
        raise TraceError(f"{len(bits)} bits shifted but never latched")
    if not out:
        raise TraceError("no byte latched")
    if sum(1 for c in changes if c > last) > 1:
        raise TraceError("SER glitches after the last bit")
    return bytes(out)


def _midi_tolerance(k):
    return k * MIDI_BIT // 100 + 2


def _midi(samples):
    line = _pin(samples, 0)
    if not line[0] or not line[-1]:
        raise TraceError("MIDI line not idle high at both ends")
    edges = _edges(line)
    out, i = [], 0
    while i < len(edges):
        start = edges[i]
        close = start + 10 * MIDI_BIT - _midi_tolerance(10)
        if close > len(line):
            raise TraceError(f"MIDI frame at {start} truncated")
        i += 1
        # slots collects bits 1..9 of the frame: eight data bits, then stop.
        level, slots, previous = 0, [], 0
        while i < len(edges) and edges[i] < close:
            offset = edges[i] - start
            k = (offset + MIDI_BIT // 2) // MIDI_BIT
            if not previous < k <= 9 or abs(offset - k * MIDI_BIT) > _midi_tolerance(k):
                raise TraceError(f"MIDI edge off the bit grid at {edges[i]}")
            slots += [level] * (k - 1 - len(slots))
            level ^= 1
            previous = k
            i += 1
        slots += [level] * (9 - len(slots))
        if slots[8] != 1:
            raise TraceError(f"MIDI frame at {start} lacks a stop bit")
        out.append(sum(bit << n for n, bit in enumerate(slots[:8])))
    if len(out) != 6:
        raise TraceError(f"MIDI trace holds {len(out)} bytes, not 6")
    on, off = out[:3], out[3:]
    if on[0] & 0xF0 != MIDI_NOTE_ON or off[0] & 0xF0 != MIDI_NOTE_OFF:
        raise TraceError("MIDI messages are not Note On then Note Off")
    if on[0] & 0x0F != off[0] & 0x0F or on[1] != off[1]:
        raise TraceError("MIDI Note On and Note Off differ in channel or note")
    if max(on[1:] + off[1:]) >= 0x80:
        raise TraceError("MIDI data byte has its top bit set")
    return bytes(out)


def _tm1638(samples):
    clock, dio = _pin(samples, 0), _pin(samples, 1)
    if not clock[0] or not clock[-1]:
        raise TraceError("TM1638 CLK not idle high at both ends")
    edges = _edges(clock)
    falls, rises = edges[0::2], edges[1::2]
    if len(rises) != TM_RISES:
        raise TraceError(f"TM1638 response has {len(rises)} clock rises")
    for a, b in zip(edges, edges[1:] + [len(clock)]):
        if b - a < TM_PHASE:
            raise TraceError(f"CLK phase of {b - a} ticks at {a}")
    for series in (falls, rises):
        for a, b in zip(series, series[1:]):
            if b - a < TM_PERIOD:
                raise TraceError(f"CLK period of {b - a} ticks at {a}")
    last = rises[-1]
    changed = set()
    for tick in _edges(dio):
        if tick > last:
            if tick - last < TM_HOLD:
                raise TraceError("DIO hold violated after the last rise")
            continue
        if clock[tick]:
            raise TraceError(f"DIO changes at {tick} while CLK is high")
        rise = next(r for r in rises if r > tick)
        if rise - tick < TM_SETUP:
            raise TraceError(f"DIO setup of {rise - tick} ticks at {rise}")
        if rise in changed:
            raise TraceError(f"DIO changes twice before the rise at {rise}")
        changed.add(rise)
    bits = [dio[r] for r in rises]
    return bytes(sum(bits[8 * n + i] << i for i in range(8)) for n in range(4))


_DECODERS = (_dshot, _hc595, _midi, _tm1638)


def decode(index, samples):
    """Return the bytes carried by profile index's trace or raise TraceError."""
    if type(index) is not int or not 0 <= index < len(_DECODERS):
        raise ValueError(f"no profile {index!r}")
    samples = list(samples)
    if not samples:
        raise TraceError("empty trace")
    for sample in samples:
        if type(sample) is not int or not 0 <= sample <= 7:
            raise TraceError(f"sample {sample!r} is not a 3-pin level")
    return _DECODERS[index](samples)
