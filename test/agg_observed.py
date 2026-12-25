"""Decode only the sampled digital pins. No access to the firmware or input vectors."""


def changes(values, mask, rising=True):
    return [t for t in range(1, len(values)) if (values[t] ^ values[t-1]) & mask
            and bool(values[t] & mask) == rising]


def octets(bits, lsb=False):
    assert bits and len(bits) % 8 == 0, 'partial or missing data'
    return bytes(sum(bit << (k if lsb else 7-k) for k, bit in enumerate(bits[i:i+8]))
                 for i in range(0, len(bits), 8))


def dshot(trace):
    starts, ends = changes(trace, 1), changes(trace, 1, False)
    assert len(starts) == len(ends) == 16
    assert not trace[0] & 1 and not trace[-1] & 1
    assert all(326 <= b-a <= 340 for a, b in zip(starts, starts[1:])), 'DShot bit pitch'
    assert len(trace) - ends[-1] >= 1000, 'missing idle'
    bits = []
    for start, end in zip(starts, ends):
        width = end - start
        assert 120 <= width <= 130 or 245 <= width <= 255, 'DShot high width'
        bits.append(int(width > 187))
    frame = octets(bits)
    word = int.from_bytes(frame, 'big')
    assert (word ^ word >> 4 ^ word >> 8 ^ word >> 12) & 15 == 0, 'DShot XOR'
    assert (word >> 5) >= 48, 'not a throttle command'
    return frame


def shift_register(trace):
    result, value, shifts = [], 0, 0
    assert not (trace[0] | trace[-1]) & 6
    for t in range(1, len(trace)):
        rising = trace[t] & ~trace[t-1]
        if rising & 2:
            assert not trace[t] & 4 and 2 <= t < len(trace)-2
            assert all((x & 1) == (trace[t] & 1) for x in trace[t-2:t+3]), 'data changed at clock'
            value = (value << 1) | (trace[t] & 1)
            shifts += 1
        if rising & 4:
            assert shifts == 8 and not (trace[t] | trace[t-1]) & 2, 'premature latch'
            result.append(value)
            value = shifts = 0
    assert shifts == 0 and result
    return bytes(result)


def midi(trace):
    # Oversample at the known DIN bit period; accept additional idle marks between messages.
    assert trace[0] & 1 and trace[-1] & 1
    t, result = 0, []
    while t < len(trace):
        if trace[t] & 1:
            t += 1
            continue
        assert t + 16000 <= len(trace), 'short MIDI byte'
        frame = []
        for bit in range(10):
            start = t + 1600*bit
            level = trace[start+800] & 1
            assert all(x & 1 == level for x in trace[start+8:start+1592]), 'MIDI edge timing'
            frame.append(level)
        assert frame[0] == 0 and frame[-1] == 1
        result.extend(octets(frame[1:-1], lsb=True))
        t += 16000
    assert len(result) == 6 and result[0] >> 4 == 9 and result[3] == result[0]-16
    assert result[1] == result[4] and result[2] and max(result[1:3] + result[4:]) < 128
    return bytes(result)


def keyscan(trace):
    falls, rises = changes(trace, 1, False), changes(trace, 1)
    assert len(falls) == len(rises) == 32 and trace[0] & trace[-1] & 1
    for low, high in zip(falls, rises):
        assert high-low >= 20 and high+2 < len(trace)
        assert all(x & 2 == trace[high] & 2 for x in trace[high-4:high+3]), 'unstable DIO'
    assert all(b-a >= 50 for a, b in zip(rises, rises[1:]))
    assert all(b-a >= 20 for a, b in zip(rises, falls[1:]))
    return octets([trace[t] >> 1 & 1 for t in rises], lsb=True)


def decode(index, samples):
    return (dshot, shift_register, midi, keyscan)[index](samples)
