"""Streaming receiver checks against the framed-output wire format, no board."""
from binascii import crc_hqx
from random import Random
import unittest

from .agg_receive import (AggReceiver, Corrupt, Data, Duplicate, FlowReorderer, Gap,
                          LaneDeframer, Raw, crc16, make_chunk, reassemble,
                          wide_pins_to_bytes)


def chunks(flow, data, size, seq=0):
    """Split ``data`` into chunks the way dispatch does, sequence per chunk."""
    out = []
    for i in range(0, len(data), size):
        out.append(make_chunk(flow, seq, data[i:i + size]))
        seq = (seq + 1) & 0xFFF
    return out


def kinds(events, kind):
    return [e for e in events if isinstance(e, kind)]


class WireFormat(unittest.TestCase):
    def test_crc_check_value(self):
        self.assertEqual(crc16(b"123456789"), 0x29B1)    # CRC-16/CCITT-FALSE check
        data = bytes(range(256))
        self.assertEqual(crc16(data), crc_hqx(data, 0xFFFF))
        self.assertEqual(crc16(data[100:], crc16(data[:100])), crc16(data))

    def test_known_chunks(self):
        self.assertEqual(make_chunk(2, 0x123, b"AB").hex(), "4123104142bf13")
        top = make_chunk(7, 0xFFF, bytes(range(32)))
        self.assertEqual(top[:3].hex(), "fffff0")
        self.assertEqual(top[-2:].hex(), "a492")

    def test_matches_test_agg_encoder(self):
        # Same construction as make_chunk in test/test_agg.py.
        for flow, seq, payload in ((0, 0, b"x"), (5, 0xABC, b"hello"), (7, 4095, b"z" * 32)):
            hdr = bytes([flow << 5 | (len(payload) - 1), seq & 0xFF, (seq >> 8 & 0xF) << 4])
            crc = crc_hqx(hdr + payload, 0xFFFF)
            self.assertEqual(make_chunk(flow, seq, payload),
                             hdr + payload + bytes([crc & 0xFF, crc >> 8]))

    def test_encoder_limits(self):
        for bad in ((8, 0, b"x"), (0, 0, b""), (0, 0, b"x" * 33)):
            with self.assertRaises(ValueError):
                make_chunk(*bad)

    def test_wide_pins(self):
        # Pin model of src/wide_out.v: uo[6] valid, uo[5:4] = d[3:2], uio[5:4] = d[1:0].
        def pins(nibble, valid):
            return (valid << 6 | (nibble >> 2) << 4, (nibble & 3) << 4)
        stream = make_chunk(1, 9, b"wide!")
        samples = []
        for i, byte in enumerate(stream):
            samples.append(pins(byte & 15, 1) + pins(byte >> 4, 0))
            if i % 3 == 0:                       # credit stall: idle clock
                samples.append(pins(0, 0) + pins(0, 0))
        self.assertEqual(wide_pins_to_bytes(samples), stream)


class Deframer(unittest.TestCase):
    def test_every_split(self):
        stream = b"".join(chunks(3, bytes(range(200)), 17))
        for cut in range(1, len(stream)):
            d = LaneDeframer("x")
            got = d.feed(stream[:cut]) + d.feed(stream[cut:]) + d.close()
            self.assertEqual(b"".join(c.payload for c in got), bytes(range(200)))
            self.assertEqual(d.discarded, 0)

    def test_byte_at_a_time_offsets(self):
        a, b = make_chunk(0, 0, b"abc"), make_chunk(1, 0, b"de")
        d = LaneDeframer("x")
        got = [c for byte in a + b for c in d.feed(bytes([byte]))]
        self.assertEqual([(c.offset, c.flow, c.payload) for c in got],
                         [(0, 0, b"abc"), (len(a), 1, b"de")])

    def test_hunts_past_corruption(self):
        good1, bad, good2 = make_chunk(0, 0, b"one"), bytearray(make_chunk(0, 1, b"two")), \
            make_chunk(0, 2, b"three")
        bad[4] ^= 0x40
        d = LaneDeframer("x")
        got = d.feed(b"\x55\xaa" + good1 + bytes(bad) + good2)
        self.assertEqual(got[0], Corrupt("x", 0, 2, "crc"))
        self.assertEqual(got[1].payload, b"one")
        self.assertEqual(got[2], Corrupt("x", 2 + len(good1), len(bad), "crc"))
        self.assertEqual(got[3].payload, b"three")

    def test_corrupt_length_field(self):
        bad = bytearray(make_chunk(0, 1, b"x" * 8))
        bad[0] ^= 0x1F                           # length 8 -> 24, boundaries drift
        stream = make_chunk(0, 0, b"a") + bytes(bad) + make_chunk(0, 2, b"b")
        d = LaneDeframer("x")
        got = d.feed(stream) + d.close()
        self.assertEqual([c.payload for c in got if not isinstance(c, Corrupt)], [b"a", b"b"])

    def test_truncated_tail(self):
        whole = make_chunk(4, 0, b"tail!")
        d = LaneDeframer("x")
        self.assertEqual(d.feed(whole[:-1]), [])
        self.assertEqual(d.close(), [Corrupt("x", 0, len(whole) - 1, "truncated")])

    def test_flags_rejected_unless_allowed(self):
        c = make_chunk(0, 5, b"f", flags=3)
        self.assertEqual([x for x in LaneDeframer().feed(c) if not isinstance(x, Corrupt)], [])
        self.assertEqual(LaneDeframer(allow_flags=True).feed(c)[0].flags, 3)

    def test_random_noise_and_bit_flips(self):
        rng = Random(5)
        sent, stream = [], bytearray()
        for seq in range(300):
            payload = bytes(rng.randrange(256) for _ in range(rng.randint(1, 32)))
            c = bytearray(make_chunk(seq % 8, seq, payload))
            if rng.random() < 0.1:
                c[rng.randrange(len(c))] ^= 1 << rng.randrange(8)
            else:
                sent.append((seq % 8, seq, payload))
            stream += c
        d = LaneDeframer()
        got = []
        for i in range(0, len(stream), 7):
            got += d.feed(stream[i:i + 7])
        got += d.close()
        good = [(c.flow, c.seq, c.payload) for c in got if not isinstance(c, Corrupt)]
        self.assertEqual(good, sent)


class Reorder(unittest.TestCase):
    def test_rollover(self):
        rx = AggReceiver(initial_seq=4090)
        rx.add_lane("a")
        data = bytes(range(256)) * 2
        events = []
        for c in chunks(6, data, 32, seq=4090):
            events += rx.feed("a", c)
        self.assertEqual([e.seq for e in events], [4090 + i & 0xFFF for i in range(16)])
        self.assertEqual(reassemble(events), {(0, 6): data})
        self.assertEqual(kinds(events, Gap) + kinds(events, Duplicate), [])

    def test_long_run_wraps_twice(self):
        rx = AggReceiver(window=8)
        rx.add_lane("a")
        n = 9000
        events = []
        for s in range(n):
            events += rx.feed("a", make_chunk(0, s, bytes([s & 0xFF])))
        self.assertEqual(len(kinds(events, Data)), n)
        self.assertEqual(reassemble(events)[(0, 0)], bytes(s & 0xFF for s in range(n)))

    def test_duplicates(self):
        rx = AggReceiver()
        rx.add_lane("a")
        rx.add_lane("b")
        events = rx.feed("a", make_chunk(0, 0, b"A") + make_chunk(0, 2, b"C"))
        events += rx.feed("b", make_chunk(0, 0, b"A"))      # behind
        events += rx.feed("b", make_chunk(0, 2, b"X"))      # buffered, different payload
        events += rx.feed("b", make_chunk(0, 1, b"B"))
        self.assertEqual(kinds(events, Duplicate), [Duplicate(0, 0, 0, "b", False),
                                                    Duplicate(0, 0, 2, "b", True)])
        self.assertEqual(reassemble(events), {(0, 0): b"ABC"})

    def test_interleaved_lanes_shared_flow(self):
        # One flow granted round-robin to three outputs that drain at different
        # rates; bytes from each lane arrive in random fragments.
        rng = Random(3)
        data = bytes(rng.randrange(256) for _ in range(3000))
        streams = {lane: bytearray() for lane in ("p3", "p4", "wide")}
        for i, c in enumerate(chunks(2, data, 16)):
            streams[rng.choice(list(streams))] += c
        rx = AggReceiver(window=256)
        for lane in streams:
            rx.add_lane(lane)
        events = []
        while any(streams.values()):
            lane = rng.choice([l for l, s in streams.items() if s])
            n = rng.randint(1, 40)
            events += rx.feed(lane, streams[lane][:n])
            del streams[lane][:n]
        events += rx.finish()
        self.assertEqual(reassemble(events), {(0, 2): data})
        self.assertEqual([e.seq for e in kinds(events, Data)], list(range(len(data) // 16 + 1)))
        self.assertEqual(kinds(events, Gap) + kinds(events, Corrupt), [])

    def test_many_flows_many_lanes_with_loss(self):
        rng = Random(8)
        sent = {f: [] for f in range(8)}
        seqs = [0] * 8
        streams = {k: bytearray() for k in range(4)}
        lost = {f: set() for f in range(8)}
        for _ in range(800):
            f = rng.randrange(8)
            payload = bytes(rng.randrange(256) for _ in range(rng.randint(1, 32)))
            c = bytearray(make_chunk(f, seqs[f], payload))
            if rng.random() < 0.05:
                c[rng.randrange(len(c))] ^= 0x10
                lost[f].add(seqs[f])
            else:
                sent[f].append((seqs[f], payload))
            streams[rng.randrange(4)] += c
            seqs[f] += 1
        rx = AggReceiver(window=1000)
        for k in streams:
            rx.add_lane(k)
        events = []
        while any(streams.values()):
            k = rng.choice([k for k, s in streams.items() if s])
            n = rng.randint(1, 64)
            events += rx.feed(k, streams[k][:n])
            del streams[k][:n]
        events += rx.finish()
        for f in range(8):
            got = [(e.seq, e.payload) for e in events if isinstance(e, Data) and e.flow == f]
            self.assertEqual(got, sent[f])
            gapped = {(g.first_seq + i) & 0xFFF for g in events
                      if isinstance(g, Gap) and g.flow == f for i in range(g.count)}
            # Losses at the tail of a flow never get a later sequence to prove them.
            self.assertTrue(gapped <= lost[f])
            self.assertEqual(gapped, {s for s in lost[f] if s < max(s for s, _ in sent[f])})
        self.assertTrue(kinds(events, Corrupt))

    def test_gap_when_lane_passes(self):
        rx = AggReceiver()
        rx.add_lane("a")
        bad = bytearray(make_chunk(1, 1, b"lost"))
        bad[-1] ^= 1
        events = rx.feed("a", make_chunk(1, 0, b"x") + bytes(bad) + make_chunk(1, 2, b"y"))
        # Hunting through the damaged bytes meets a header that claims more
        # bytes than have arrived, so seq 2 waits for more input (or close).
        self.assertEqual([type(e).__name__ for e in events], ["Data"])
        events = rx.feed("a", make_chunk(1, 3, b"z" * 32))
        self.assertEqual([type(e).__name__ for e in events], ["Corrupt", "Gap", "Data", "Data"])
        self.assertEqual(events[1], Gap(0, 1, 1, 1, "passed"))
        self.assertEqual(reassemble(events), {(0, 1): b"y" + b"z" * 32})

    def test_gap_waits_for_every_lane(self):
        rx = AggReceiver()
        rx.add_lane("a")
        rx.add_lane("b")
        events = rx.feed("a", make_chunk(0, 0, b"0")) + rx.feed("b", make_chunk(0, 1, b"1"))
        events += rx.feed("a", make_chunk(0, 3, b"3"))
        self.assertEqual(kinds(events, Gap), [])            # 2 may still be on b
        events += rx.feed("b", make_chunk(0, 4, b"4"))
        self.assertEqual(kinds(events, Gap), [Gap(0, 0, 2, 1, "passed")])
        self.assertEqual(reassemble(events), {(0, 0): b"0134"})

    def test_configured_lanes_and_close(self):
        rx = AggReceiver(flow_lanes={0: {"a", "b"}})
        rx.add_lane("a")
        rx.add_lane("b")
        events = rx.feed("a", make_chunk(0, 1, b"1") + make_chunk(0, 2, b"2"))
        self.assertEqual(events, [])                         # b has not reported yet
        events = rx.close_lane("b")
        self.assertEqual(events[0], Gap(0, 0, 0, 1, "passed"))
        self.assertEqual(reassemble(events), {(0, 0): b"12"})

    def test_window_bounds_buffer(self):
        # "never" holds back lane-passed gaps, so only the window can force them.
        order = FlowReorderer(window=4, flow_lanes={0: {"a", "never"}})
        d = LaneDeframer("a")
        out = []
        for s in (1, 2, 6):
            out += order.push(0, d.feed(make_chunk(0, s, bytes([48 + s])))[0])
        self.assertEqual(out, [Gap(0, 0, 0, 1, "window"), Data(0, 0, 1, b"1", "a"),
                               Data(0, 0, 2, b"2", "a")])
        self.assertEqual(order.flush(), [Gap(0, 0, 3, 3, "flush"), Data(0, 0, 6, b"6", "a")])
        far = order.push(0, d.feed(make_chunk(0, 100, b"d"))[0])
        self.assertEqual(far, [Gap(0, 0, 7, 90, "window")])
        self.assertEqual(len(order.flows[(0, 0)].pending), 1)

    def test_window_limit_enforced(self):
        with self.assertRaises(ValueError):
            FlowReorderer(window=2048)

    def test_expect_mid_stream_and_reset(self):
        rx = AggReceiver()
        rx.add_lane("a")
        rx.expect(3, 0x7F0)                                  # value read from SEQ[3]
        events = rx.feed("a", make_chunk(3, 0x7F0, b"m"))
        self.assertEqual(kinds(events, Data)[0].seq, 0x7F0)
        events = rx.feed("a", make_chunk(3, 0, b"r"))        # chip reset: looks stale
        self.assertIsInstance(events[0], Duplicate)
        rx.reset_flow(3)
        self.assertEqual(rx.feed("a", make_chunk(3, 0, b"r"))[0].payload, b"r")

    def test_groups_are_independent(self):
        rx = AggReceiver()
        rx.add_lane("chipA", group="A")
        rx.add_lane("chipB", group="B")
        events = rx.feed("chipA", make_chunk(0, 0, b"a")) + rx.feed("chipB", make_chunk(0, 0, b"b"))
        self.assertEqual(reassemble(events), {("A", 0): b"a", ("B", 0): b"b"})
        self.assertEqual(kinds(events, Duplicate), [])

    def test_raw_lane(self):
        rx = AggReceiver()
        rx.add_lane("raw", framed=False)
        self.assertEqual(rx.feed("raw", b"ab") + rx.feed("raw", b"c"),
                         [Raw("raw", 0, b"ab"), Raw("raw", 2, b"c")])
        self.assertEqual(rx.finish(), [])

    def test_lane_errors(self):
        rx = AggReceiver()
        rx.add_lane("a")
        with self.assertRaises(ValueError):
            rx.add_lane("a")
        with self.assertRaises(KeyError):
            rx.feed("b", b"")
        rx.close_lane("a")
        with self.assertRaises(ValueError):
            rx.feed("a", b"x")


if __name__ == "__main__":
    unittest.main()
