"""Controls for the independent overload scorer. Run via unittest discover."""
from copy import deepcopy
from random import Random
import unittest

from test_agg_pin_audit import make_single_flow_case, encode_frame
from agg_saturation import score


def example(framed=False, wrong=False):
    rng = Random(43)
    src = bytes(rng.randrange(256) for _ in range(704))
    # Reject byte 402 through 416, spanning two frames. Both frames must
    # disappear in full on framed input; raw should lose just the 15 bytes.
    attempts = [[138 + 100 * (i + (3 + i // 16 * 5 if framed else 0)), b,
                 int(i < 402 or i > 416)] for i, b in enumerate(src)]
    payload = src[:400] + src[432:] if framed else src[:402] + src[417:]
    if wrong:
        payload = bytes([payload[0] ^ 1]) + payload[1:]
    host = dict(status=[16] + [0] * 5, sent=[len(payload)], seq=[(len(payload) + 15) // 16],
                alloc=2, fill=[0] * 6, drops=[15] + [0] * 5, rx_gap=[int(framed)] + [0] * 5,
                rx_crc_err=[0] * 6, rx_dup=[0] * 6, rx_flow_err=[0] * 6)
    meta = dict(host_reads={'release': host}, traffic_start_cycle=0, clock_hz=50_000_000,
                tier='rtl', host_div=50, case='overflow_framed' if framed else 'overflow_raw',
                overload=True, attempts=attempts, offered={'hex': src.hex()})
    if framed:
        wire = b''.join(encode_frame(0, i, src[16*i:16*i+16]) for i in range(44))
        meta['inputs'] = {'0': {'line_hex': wire.hex()}}
    c = make_single_flow_case(payload, [16], port='3', drops={'0': 15}, metadata=meta)
    c['edges']['4'] = []
    return c


class SaturationTests(unittest.TestCase):
    def test_exact_accounting(self):
        for framed, rollback in [(True, 17), (False, 0)]:
            row = score(example(framed))
            self.assertEqual(row['rolled_back_bytes'], rollback)
            self.assertEqual(row['rejected_pushes'], 15)
            self.assertEqual(row['lost'], rollback + 15)
            self.assertIsNone(row['gate_edges_matched'])

    def test_bad_payload_with_matching_crc_and_expected(self):
        with self.assertRaisesRegex(ValueError, 'accepted pushes'):
            score(example(wrong=True))

    def test_early_restart_and_missing_attempt(self):
        c = example()
        c['metadata']['attempts'][420][0] -= 4
        with self.assertRaisesRegex(ValueError, 'sampling phase'):
            score(c)
        c['metadata']['attempts'].pop()
        with self.assertRaisesRegex(ValueError, 'missing or extra'):
            score(c)

    def test_silent_loss(self):
        c = example()
        c['metadata']['host_reads']['release']['status'][0] = 0
        with self.assertRaisesRegex(ValueError, 'overrun flags'):
            score(c)

    def test_gate_time_skew(self):
        c = example()
        gate = deepcopy(c)
        gate['metadata'].update(tier='gate', attempts=[])
        self.assertTrue(score(c, gate)['gate_edges_matched'])
        gate['edges']['3'][8][0] += 1
        with self.assertRaisesRegex(ValueError, 'waveform mismatch'):
            score(c, gate)
