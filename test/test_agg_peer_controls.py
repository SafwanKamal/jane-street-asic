"""Positive and negative controls for the independent held-out decoders.

Each test builds a trace by hand from the profile's timing, so it checks
agg_heldout_peer against the protocol rather than against the trial's own
generator. Run with: python -m unittest test.test_agg_peer_controls
"""
import os
import random
import sys
import unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from agg_heldout_peer import TraceError, decode  # noqa: E402


def _set(trace, bit, start, end, level):
    for i in range(start, end):
        trace[i] = trace[i] | 1 << bit if level else trace[i] & ~(1 << bit)


def _dshot_value(throttle, telemetry=0):
    data = throttle << 1 | telemetry
    return data << 4 | (data ^ data >> 4 ^ data >> 8) & 0xF


def dshot(value, pitch=333, gap=0, highs=(125, 250), lead=40, tail=400):
    trace = [0] * lead
    for i in range(16):
        bit = value >> (15 - i) & 1
        width = pitch + (gap if i == 7 else 0)
        high = highs[bit]
        trace += [1] * high + [0] * (width - high)
    return trace + [0] * tail


def hc595(data, half=3, lead=6, gap=5):
    """SER changes while SRCLK is low, mid-way through the low phase."""
    trace = [0] * lead
    for byte in data:
        for i in range(8):
            bit = byte >> (7 - i) & 1
            trace += [bit] * half + [bit | 2] * half
        trace += [bit] * gap + [bit | 4] * half + [bit] * half
    return trace + [0] * gap


def midi(data, bit=1600, idles=None, lead=500, tail=3000):
    trace = [1] * lead
    for n, byte in enumerate(data):
        levels = [0] + [byte >> i & 1 for i in range(8)] + [1]
        for level in levels:
            trace += [level] * bit
        trace += [1] * (idles[n] if idles else 0)
    return trace + [1] * tail


def tm1638(data, low=25, high=25, delay=4, lead=60, tail=60):
    trace = [1] * lead
    dio = 0
    for byte in data:
        for i in range(8):
            trace += [dio << 1] * delay
            dio = byte >> i & 1
            trace += [dio << 1] * (low - delay) + [dio << 1 | 1] * high
    return trace + [dio << 1 | 1] * tail


class DShotControls(unittest.TestCase):
    def test_decodes_frames(self):
        for throttle in (48, 1000, 2047, 0):
            for telemetry in (0, 1):
                value = _dshot_value(throttle, telemetry)
                want = value.to_bytes(2, "big")
                self.assertEqual(decode(0, dshot(value)), want)
                self.assertEqual(decode(0, dshot(value, pitch=334)), want)
                self.assertEqual(decode(0, dshot(value, gap=5)), want)

    def test_tolerance_edges(self):
        value = _dshot_value(1234)
        decode(0, dshot(value, pitch=323, highs=(115, 260)))
        decode(0, dshot(value, pitch=344, gap=8, highs=(135, 240)))
        for kwargs in ({"pitch": 322}, {"pitch": 345}, {"gap": 20},
                       {"highs": (114, 250)}, {"highs": (125, 261)},
                       {"highs": (187, 250)}):
            with self.subTest(**kwargs), self.assertRaises(TraceError):
                decode(0, dshot(value, **kwargs))

    def test_rejects_corruption(self):
        value = _dshot_value(1500, 1)
        good = dshot(value)
        bad = list(good)
        bad[40 + 333 * 3 + 200] ^= 1  # glitch inside a low phase
        broken = {
            "glitch": bad,
            "checksum": dshot(value ^ 1),
            "truncated": good[:40 + 333 * 15 + 260],
            "starts high": [1] + good,
            "ends high": good + [1],
            "extra pulse": good + [1] * 125 + [0] * 300,
            "missing pulse": dshot(value)[:40 + 333 * 15] + [0] * 400,
        }
        for name, trace in broken.items():
            with self.subTest(name), self.assertRaises(TraceError):
                decode(0, trace)

    def test_reads_only_pin0(self):
        value = _dshot_value(777)
        rng = random.Random(1)
        noisy = [s | rng.randrange(4) << 1 for s in dshot(value)]
        self.assertEqual(decode(0, noisy), value.to_bytes(2, "big"))


class HC595Controls(unittest.TestCase):
    def test_decodes_bytes(self):
        for data in (b"\xa5", b"\x00\xff\x5a\x81", bytes(range(0, 256, 17))):
            self.assertEqual(decode(1, hc595(data)), data)
            self.assertEqual(decode(1, hc595(data, half=2, gap=2)), data)

    def test_rejects_corruption(self):
        good = hc595(b"\x3c\xc3")
        lead, half = 6, 3
        rise = lead + half  # first SRCLK rise
        setup = list(good)
        setup[rise - 1] ^= 1
        hold = list(good)
        hold[rise + 1] ^= 1
        glitch = list(good)
        glitch[rise + 1 + half] ^= 2  # SRCLK low -> extra rise
        latch_glitch = list(good)
        latch_glitch[lead + 2] |= 4
        ser_glitch = hc595(b"\x3c\xc3", half=6)
        ser_glitch[6 + 6 + 6 + 1] ^= 1  # second bit's low phase, clear of setup
        broken = {
            "setup": setup,
            "hold": hold,
            "extra shift edge": glitch,
            "early latch": latch_glitch,
            "SER double change": ser_glitch,
            "short pulse": hc595(b"\x3c", half=1),
            "no latch": [s & 3 for s in good],
            "truncated": good[:-8],
            "clock not idle": [2] + good,
            "nine bits": hc595(b"\x01")[:6] + [0, 0, 0, 2, 2, 2] + hc595(b"\x01")[6:],
        }
        for name, trace in broken.items():
            with self.subTest(name), self.assertRaises(TraceError):
                decode(1, trace)

    def test_idle_between_latched_words(self):
        # A final 1 may return to idle before the latch and the next word
        # can legitimately start at 1. No clock edge observes the idle 0.
        first = hc595(b'\x01', half=5)
        last_fall = 6 + 8 * 10
        _set(first, 0, last_fall, len(first), 0)
        trace = first + hc595(b'\x81', half=5)
        self.assertEqual(decode(1, trace), b'\x01\x81')
        trace[last_fall + 2] ^= 1
        with self.assertRaises(TraceError):
            decode(1, trace)

    def test_latch_setup(self):
        data = b"\x96"
        good = hc595(data, gap=0)
        self.assertEqual(decode(1, good), data)
        last_rise = 6 + 3 * 15  # eighth SRCLK rise, 3-tick phases
        for lag, ok in ((2, True), (1, False)):
            trace = [s & 3 for s in good]
            _set(trace, 2, last_rise + lag, last_rise + lag + 3, 1)
            with self.subTest(lag=lag):
                if ok:
                    self.assertEqual(decode(1, trace), data)
                else:
                    self.assertRaises(TraceError, decode, 1, trace)


class MidiControls(unittest.TestCase):
    MESSAGE = bytes([0x93, 60, 100, 0x83, 60, 64])

    def test_decodes_messages(self):
        self.assertEqual(decode(2, midi(self.MESSAGE)), self.MESSAGE)
        idles = [0, 1, 777, 5000, 3, 0]
        self.assertEqual(decode(2, midi(self.MESSAGE, idles=idles)), self.MESSAGE)
        for channel in (0, 15):
            msg = bytes([0x90 | channel, 127, 0, 0x80 | channel, 127, 127])
            self.assertEqual(decode(2, midi(msg)), msg)

    def test_baud_tolerance(self):
        for bit in (1584, 1616):
            self.assertEqual(decode(2, midi(self.MESSAGE, bit=bit)), self.MESSAGE)
        for bit in (1575, 1625):
            with self.subTest(bit=bit), self.assertRaises(TraceError):
                decode(2, midi(self.MESSAGE, bit=bit))

    def test_rejects_corruption(self):
        good = midi(self.MESSAGE)
        glitch = list(good)
        glitch[500 + 1600 * 3 + 800] ^= 1
        start_glitch = list(good)
        start_glitch[500 + 400] = 1
        broken = {
            "glitch": glitch,
            "start glitch": start_glitch,
            "truncated": good[:500 + 16000 * 5 + 1600 * 8],
            "five bytes": midi(self.MESSAGE[:5]),
            "seven bytes": midi(self.MESSAGE + b"\x00"),
            "running status": midi(bytes([0x93, 60, 100, 60, 0, 0])),
            "other note": midi(bytes([0x93, 60, 100, 0x83, 61, 64])),
            "other channel": midi(bytes([0x93, 60, 100, 0x84, 60, 64])),
            "reversed": midi(bytes([0x83, 60, 64, 0x93, 60, 100])),
            "data top bit": midi(bytes([0x93, 0xBC, 100, 0x83, 0xBC, 64])),
            "starts low": [0] + good,
        }
        # A framing error: data bit 7 low and the stop bit low.
        framing = list(good)
        framing[500 + 1600 * 9:500 + 1600 * 10] = [0] * 1600
        broken["framing"] = framing
        for name, trace in broken.items():
            with self.subTest(name), self.assertRaises(TraceError):
                decode(2, trace)

    def test_reads_only_pin0(self):
        rng = random.Random(2)
        noisy = [s | rng.randrange(4) << 1 for s in midi(self.MESSAGE)]
        self.assertEqual(decode(2, noisy), self.MESSAGE)


class TM1638Controls(unittest.TestCase):
    DATA = bytes([0x01, 0x80, 0x5A, 0xF3])

    def test_decodes_response(self):
        self.assertEqual(decode(3, tm1638(self.DATA)), self.DATA)
        self.assertEqual(decode(3, tm1638(self.DATA, low=30, high=20, delay=0)),
                         self.DATA)
        self.assertEqual(decode(3, tm1638(self.DATA, low=20, high=30, delay=15)),
                         self.DATA)
        for data in (bytes(4), b"\xff" * 4):
            self.assertEqual(decode(3, tm1638(data)), data)

    def test_rejects_timing(self):
        for kwargs in ({"low": 19, "high": 31}, {"low": 31, "high": 19},
                       {"low": 24, "high": 25}, {"low": 25, "high": 25, "delay": 21}):
            with self.subTest(**kwargs), self.assertRaises(TraceError):
                decode(3, tm1638(self.DATA, **kwargs))

    def test_rejects_corruption(self):
        good = tm1638(self.DATA)
        rise = 60 + 50 * 5 + 25  # sixth rise; each bit is 25 low + 25 high
        high_change = list(good)
        for i in range(rise + 3, len(good)):
            high_change[i] ^= 2
        double = list(good)
        double[rise - 15] ^= 2
        clk_glitch = list(good)
        clk_glitch[rise + 10] &= ~1
        last = 60 + 50 * 31 + 25
        broken = {
            "DIO changes while high": high_change,
            "DIO double change": double,
            "CLK glitch": clk_glitch,
            "truncated": good[:last - 10],
            "short last high": good[:last + 19],
            "31 rises": good[:60 + 50 * 31] + [3] * 60,
            "33 rises": good + [0] * 25 + [1] * 25,
            "clock idle low": [0] + good,
        }
        for name, trace in broken.items():
            with self.subTest(name), self.assertRaises(TraceError):
                decode(3, trace)

    def test_reads_pins_independently(self):
        rng = random.Random(3)
        noisy = [s | rng.randrange(2) << 2 for s in tm1638(self.DATA)]
        self.assertEqual(decode(3, noisy), self.DATA)
        moved = [(s & 1) | (s & 2) << 1 for s in tm1638(self.DATA)]
        self.assertEqual(decode(3, moved), bytes(4))


class InputControls(unittest.TestCase):
    def test_rejects_bad_input(self):
        trace = dshot(_dshot_value(100))
        for index in (-1, 4, "0", 1.0, True):
            with self.subTest(index=index), self.assertRaises(ValueError):
                decode(index, trace)
        for sample in (8, -1, 1.0, None, True):
            with self.subTest(sample=sample), self.assertRaises(TraceError):
                decode(0, trace[:50] + [sample] + trace[50:])
        with self.assertRaises(TraceError):
            decode(0, [])

    def test_profiles_reject_each_other(self):
        traces = {0: dshot(_dshot_value(500)), 1: hc595(b"\x42"),
                  2: midi(MidiControls.MESSAGE), 3: tm1638(TM1638Controls.DATA)}
        for owner, trace in traces.items():
            for index in range(4):
                if index != owner:
                    with self.subTest(owner=owner, index=index), \
                            self.assertRaises(TraceError):
                        decode(index, trace)

    def test_random_bit_flips_never_decode_wrong(self):
        rng = random.Random(4)
        cases = [(0, dshot(_dshot_value(1999, 1))), (1, hc595(b"\x9e\x07")),
                 (2, midi(MidiControls.MESSAGE)), (3, tm1638(TM1638Controls.DATA))]
        for index, trace in cases:
            want = decode(index, trace)
            for _ in range(300):
                bad = list(trace)
                bad[rng.randrange(len(bad))] ^= 1 << rng.randrange(3)
                try:
                    got = decode(index, bad)
                except TraceError:
                    continue
                self.assertEqual(got, want, (index, "corruption changed the payload"))


if __name__ == "__main__":
    unittest.main()
