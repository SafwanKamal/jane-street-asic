"""Independent unit and adversarial mutation tests for tools/agg_pin_audit.py."""

from __future__ import annotations

import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

REPO_ROOT = Path(__file__).resolve().parents[1]
TOOLS_DIR = REPO_ROOT / "tools"
if str(TOOLS_DIR) not in sys.path:
    sys.path.insert(0, str(TOOLS_DIR))

import agg_pin_audit as oracle


def encode_frame(
    flow: int,
    seq: int,
    payload: bytes,
    *,
    flags: int = 0,
    crc_override: int | None = None,
) -> bytes:
    """Independent wire-format frame encoder for tests (from docs/aggregator-regs.md + port_ctl.v)."""
    assert 0 <= flow <= 7
    assert 0 <= seq <= 4095
    assert 1 <= len(payload) <= 32
    assert 0 <= flags <= 15
    hdr0 = ((flow & 0x7) << 5) | ((len(payload) - 1) & 0x1F)
    hdr1 = seq & 0xFF
    hdr2 = (((seq >> 8) & 0x0F) << 4) | (flags & 0x0F)
    body = bytes([hdr0, hdr1, hdr2]) + payload
    crc = oracle.crc16_ccitt_false(body) if crc_override is None else crc_override
    return body + bytes([crc & 0xFF, (crc >> 8) & 0xFF])


def bytes_to_edges(data: bytes, start_cycle: int = 10, step: int = 4) -> list[list[int]]:
    """Serialize bytes MSB-first into [cycle, mosi] rising-SCK samples."""
    edges: list[list[int]] = []
    cycle = start_cycle
    for byte in data:
        for shift in range(7, -1, -1):
            edges.append([cycle, (byte >> shift) & 1])
            cycle += step
    return edges


def chunk_payload(data: bytes, sizes: list[int]) -> list[bytes]:
    chunks: list[bytes] = []
    pos = 0
    idx = 0
    while pos < len(data):
        sz = sizes[idx % len(sizes)]
        chunks.append(data[pos : pos + sz])
        pos += sz
        idx += 1
    return chunks


def make_single_flow_case(
    payload: bytes = b"hello agg9b pin oracle world!!",
    chunk_sizes: list[int] | None = None,
    flow: int = 0,
    port: str = "0",
    drops: dict[str, int] | None = None,
    metadata: dict | None = None,
) -> dict:
    if chunk_sizes is None:
        chunk_sizes = [7, 5, 11, 7]
    chunks = chunk_payload(payload, chunk_sizes)
    stream = b"".join(encode_frame(flow, seq, ch) for seq, ch in enumerate(chunks))
    return {
        "expected": {str(flow): payload.hex()},
        "edges": {port: bytes_to_edges(stream)},
        "drops": {str(flow): 0} if drops is None else drops,
        "metadata": {"name": "single_flow"} if metadata is None else metadata,
    }


class TestAggPinAuditPositive(unittest.TestCase):
    def test_crc16_standard_vector(self) -> None:
        self.assertEqual(oracle.crc16_ccitt_false(b"123456789"), 0x29B1)

    def test_single_flow_single_lane(self) -> None:
        case = make_single_flow_case()
        report = oracle.audit_case(case, "single")
        self.assertTrue(report.ok, report.errors)
        self.assertEqual(report.total_chunks, 4)
        self.assertEqual(report.total_bytes, 30)
        self.assertEqual(report.total_drops, 0)

    def test_min_and_max_chunk_lengths(self) -> None:
        payload = bytes(range(33))  # 1-byte chunk + 32-byte chunk
        case = make_single_flow_case(payload=payload, chunk_sizes=[1, 32])
        report = oracle.audit_case(case)
        self.assertTrue(report.ok, report.errors)
        self.assertEqual(report.total_chunks, 2)
        self.assertEqual(report.total_bytes, 33)

    def test_multi_flow_multi_lane_with_idle_port(self) -> None:
        p0 = bytes(range(0x10, 0x35))  # 37 bytes
        p2 = bytes(range(0xA0, 0xC0))  # 32 bytes
        c0 = chunk_payload(p0, [10, 12, 15])
        c2 = chunk_payload(p2, [16, 16])

        # Interleave flow 0 and flow 2 on port 0 and port 1; port 2 is idle.
        lane0 = encode_frame(0, 0, c0[0]) + encode_frame(2, 0, c2[0]) + encode_frame(0, 2, c0[2])
        lane1 = encode_frame(2, 1, c2[1]) + encode_frame(0, 1, c0[1])

        case = {
            "expected": {"0": p0.hex(), "2": p2.hex()},
            "edges": {
                "0": bytes_to_edges(lane0, start_cycle=100, step=2),
                "1": bytes_to_edges(lane1, start_cycle=10, step=2),
                "2": [],
            },
            "drops": {"0": 0, "2": 0},
            "metadata": {"name": "multi_flow_idle_port"},
        }
        report = oracle.audit_case(case)
        self.assertTrue(report.ok, report.errors)
        self.assertEqual(report.total_chunks, 5)
        self.assertEqual(report.total_bytes, len(p0) + len(p2))

    def test_reordered_split_lanes_with_lane_skew(self) -> None:
        """Lane skew: lane 1 delivers seq 1 and seq 3 earlier in cycles than lane 0 delivers seq 0 and seq 2."""
        payload = b"ABCD1234EFGH5678IJKL9012"
        chunks = chunk_payload(payload, [6, 6, 6, 6])
        lane0 = encode_frame(3, 0, chunks[0]) + encode_frame(3, 2, chunks[2])
        lane1 = encode_frame(3, 1, chunks[1]) + encode_frame(3, 3, chunks[3])

        case = {
            "expected": {"3": payload.hex()},
            "edges": {
                "0": bytes_to_edges(lane0, start_cycle=500, step=3),
                "1": bytes_to_edges(lane1, start_cycle=5, step=3),
            },
            "drops": {"3": 0},
            "metadata": {"name": "reordered_split_lanes_skew"},
        }
        report = oracle.audit_case(case)
        self.assertTrue(report.ok, report.errors)
        self.assertEqual(report.flows["3"].ports, ["0", "1"])

    def test_missing_measurement_is_not_zero(self) -> None:
        report = oracle.audit_case(make_single_flow_case(drops={}))
        self.assertFalse(report.ok)
        self.assertIn('Missing measured drops', ' '.join(report.errors))

    def test_deliberate_overload_requires_nonzero_drops_and_exact_accepted(self) -> None:
        accepted = b"accepted-subset-of-offered-stream"
        case = make_single_flow_case(
            payload=accepted,
            chunk_sizes=[11, 11, 11],
            drops={"0": 7},
            metadata={"name": "overload_ok", "overload": True},
        )
        report = oracle.audit_case(case)
        self.assertTrue(report.ok, report.errors)
        self.assertTrue(report.overload)
        self.assertEqual(report.total_drops, 7)

    def test_max_unambiguous_chunks_4095_passes(self) -> None:
        chunks = [bytes([i & 0xFF]) for i in range(4095)]
        payload = b"".join(chunks)
        stream = b"".join(encode_frame(0, seq, ch) for seq, ch in enumerate(chunks))
        case = {
            "expected": {"0": payload.hex()},
            "edges": {"0": bytes_to_edges(stream, start_cycle=0, step=1)},
            "drops": {"0": 0},
            "metadata": {"name": "max_4095_chunks"},
        }
        report = oracle.audit_case(case)
        self.assertTrue(report.ok, report.errors)
        self.assertEqual(report.total_chunks, 4095)

    def test_cases_wrapper_and_cli_multiple_files(self) -> None:
        case1 = make_single_flow_case(payload=b"first-case-data", metadata={"name": "c1"})
        case2 = make_single_flow_case(
            payload=b"second-case-overload",
            drops={"0": 2},
            metadata={"name": "c2", "overload": True},
        )
        with tempfile.TemporaryDirectory() as tmp:
            p1 = Path(tmp) / "single.json"
            p2 = Path(tmp) / "bundle.json"
            p1.write_text(json.dumps(case1), encoding="utf-8")
            p2.write_text(json.dumps({"cases": [case1, case2]}), encoding="utf-8")

            proc = subprocess.run(
                [sys.executable, str(TOOLS_DIR / "agg_pin_audit.py"), str(p1), str(p2), "--json"],
                capture_output=True,
                text=True,
                check=False,
            )
            self.assertEqual(proc.returncode, 0, proc.stderr + proc.stdout)
            out = json.loads(proc.stdout)
            self.assertTrue(out["ok"])
            self.assertEqual(len(out["cases"]), 3)


class TestAggPinAuditAdversarialMutations(unittest.TestCase):
    def test_mutation_payload_bit_flip(self) -> None:
        case = make_single_flow_case()
        # Flip a bit inside the first frame's payload (byte 3 -> edge 24..31)
        case["edges"]["0"][27][1] ^= 1
        report = oracle.audit_case(case)
        self.assertFalse(report.ok)
        self.assertTrue(any("CRC16 mismatch" in e for e in report.errors), report.errors)

    def test_mutation_valid_crc_wrong_data(self) -> None:
        payload = b"original-payload-bytes"
        bad_payload = b"original-payloXd-bytes"
        chunks = chunk_payload(bad_payload, [11, 11])
        stream = b"".join(encode_frame(0, seq, ch) for seq, ch in enumerate(chunks))
        case = {
            "expected": {"0": payload.hex()},
            "edges": {"0": bytes_to_edges(stream)},
            "drops": {"0": 0},
            "metadata": {"name": "valid_crc_wrong_data"},
        }
        report = oracle.audit_case(case)
        self.assertFalse(report.ok)
        self.assertTrue(any("payload mismatch" in e for e in report.errors), report.errors)

    def test_mutation_header_bit_flip_crc_fail(self) -> None:
        case = make_single_flow_case()
        # Flip a bit in hdr0 (flow/length byte, edges 0..7)
        case["edges"]["0"][1][1] ^= 1
        report = oracle.audit_case(case)
        self.assertFalse(report.ok)

    def test_mutation_header_length_corruption_causes_framing_error(self) -> None:
        payload = b"0123456789abcdef"
        f0 = bytearray(encode_frame(0, 0, payload[:8]))
        f1 = encode_frame(0, 1, payload[8:])
        # Increase declared length in hdr0 by 1 (now 9 instead of 8)
        f0[0] = (f0[0] & 0xE0) | 8
        stream = bytes(f0) + f1
        case = {
            "expected": {"0": payload.hex()},
            "edges": {"0": bytes_to_edges(stream)},
            "drops": {"0": 0},
            "metadata": {},
        }
        report = oracle.audit_case(case)
        self.assertFalse(report.ok)

    def test_mutation_nonzero_flags_with_valid_crc(self) -> None:
        payload = b"flag-test-data"
        stream = encode_frame(0, 0, payload, flags=0x1)
        case = {
            "expected": {"0": payload.hex()},
            "edges": {"0": bytes_to_edges(stream)},
            "drops": {"0": 0},
            "metadata": {"name": "bad_flags"},
        }
        report = oracle.audit_case(case)
        self.assertFalse(report.ok)
        self.assertTrue(any("illegal nonzero flags" in e for e in report.errors), report.errors)

    def test_mutation_truncation_bit_level(self) -> None:
        case = make_single_flow_case()
        case["edges"]["0"].pop()  # drop 1 rising SCK bit
        report = oracle.audit_case(case)
        self.assertFalse(report.ok)
        self.assertTrue(any("not a multiple of 8" in e for e in report.errors), report.errors)

    def test_mutation_truncation_header_bytes(self) -> None:
        stream = encode_frame(0, 0, b"abcd")[:4]
        case = {
            "expected": {"0": b"abcd".hex()},
            "edges": {"0": bytes_to_edges(stream)},
            "drops": {"0": 0},
            "metadata": {},
        }
        report = oracle.audit_case(case)
        self.assertFalse(report.ok)
        self.assertTrue(any("truncated frame" in e for e in report.errors), report.errors)

    def test_mutation_truncation_mid_payload_and_crc(self) -> None:
        full = encode_frame(0, 0, b"abcdefghij")
        for cut in (1, 2, 5):  # drop 1 CRC byte, both CRC bytes, or part of payload
            case = {
                "expected": {"0": b"abcdefghij".hex()},
                "edges": {"0": bytes_to_edges(full[:-cut])},
                "drops": {"0": 0},
                "metadata": {},
            }
            report = oracle.audit_case(case)
            self.assertFalse(report.ok, f"expected fail for cut={cut}")
            self.assertTrue(any("truncated frame" in e for e in report.errors), report.errors)

    def test_mutation_wrong_order_same_lane(self) -> None:
        payload = b"FIRST_CHUNK_SECOND_CHUNK"
        c0, c1 = payload[:12], payload[12:]
        # Transmit seq 1 before seq 0 on the same lane
        stream = encode_frame(0, 1, c1) + encode_frame(0, 0, c0)
        case = {
            "expected": {"0": payload.hex()},
            "edges": {"0": bytes_to_edges(stream)},
            "drops": {"0": 0},
            "metadata": {"name": "wrong_order_same_lane"},
        }
        report = oracle.audit_case(case)
        self.assertFalse(report.ok)
        self.assertTrue(any("out-of-order seq" in e for e in report.errors), report.errors)

    def test_mutation_wrong_order_swapped_payloads(self) -> None:
        payload = b"AAAAABBBBB"
        stream = encode_frame(0, 0, b"BBBBB") + encode_frame(0, 1, b"AAAAA")
        case = {
            "expected": {"0": payload.hex()},
            "edges": {"0": bytes_to_edges(stream)},
            "drops": {"0": 0},
            "metadata": {"name": "swapped_payloads"},
        }
        report = oracle.audit_case(case)
        self.assertFalse(report.ok)
        self.assertTrue(any("payload mismatch" in e for e in report.errors), report.errors)

    def test_mutation_reordered_within_split_lane(self) -> None:
        """Split across two lanes, but lane 0 emits seq 2 before seq 0 (illegal within-lane reorder)."""
        payload = b"0000111122223333"
        chunks = chunk_payload(payload, [4, 4, 4, 4])
        lane0 = encode_frame(0, 2, chunks[2]) + encode_frame(0, 0, chunks[0])
        lane1 = encode_frame(0, 1, chunks[1]) + encode_frame(0, 3, chunks[3])
        case = {
            "expected": {"0": payload.hex()},
            "edges": {
                "0": bytes_to_edges(lane0),
                "1": bytes_to_edges(lane1),
            },
            "drops": {"0": 0},
            "metadata": {"name": "reordered_within_split_lane"},
        }
        report = oracle.audit_case(case)
        self.assertFalse(report.ok)
        self.assertTrue(any("out-of-order seq" in e for e in report.errors), report.errors)

    def test_mutation_drop_middle_chunk_gap(self) -> None:
        payload = b"chunk0chunk1chunk2"
        chunks = chunk_payload(payload, [6, 6, 6])
        stream = encode_frame(0, 0, chunks[0]) + encode_frame(0, 2, chunks[2])
        case = {
            "expected": {"0": payload.hex()},
            "edges": {"0": bytes_to_edges(stream)},
            "drops": {"0": 0},
            "metadata": {},
        }
        report = oracle.audit_case(case)
        self.assertFalse(report.ok)
        self.assertTrue(any("sequence gap" in e for e in report.errors), report.errors)

    def test_mutation_drop_first_chunk_missing_seq0(self) -> None:
        payload = b"chunk0chunk1"
        stream = encode_frame(0, 1, payload[6:])
        case = {
            "expected": {"0": payload.hex()},
            "edges": {"0": bytes_to_edges(stream)},
            "drops": {"0": 0},
            "metadata": {},
        }
        report = oracle.audit_case(case)
        self.assertFalse(report.ok)
        self.assertTrue(any("sequence gap" in e for e in report.errors), report.errors)

    def test_mutation_drop_last_chunk_missing_bytes(self) -> None:
        payload = b"chunk0chunk1"
        stream = encode_frame(0, 0, payload[:6])
        case = {
            "expected": {"0": payload.hex()},
            "edges": {"0": bytes_to_edges(stream)},
            "drops": {"0": 0},
            "metadata": {},
        }
        report = oracle.audit_case(case)
        self.assertFalse(report.ok)
        self.assertTrue(any("payload mismatch" in e for e in report.errors), report.errors)

    def test_mutation_extra_chunk_beyond_expected(self) -> None:
        payload = b"chunk0"
        stream = encode_frame(0, 0, payload) + encode_frame(0, 1, b"extra")
        case = {
            "expected": {"0": payload.hex()},
            "edges": {"0": bytes_to_edges(stream)},
            "drops": {"0": 0},
            "metadata": {},
        }
        report = oracle.audit_case(case)
        self.assertFalse(report.ok)
        self.assertTrue(any("payload mismatch" in e for e in report.errors), report.errors)

    def test_mutation_unexpected_drop_count_in_lossless_trial(self) -> None:
        case = make_single_flow_case(drops={"0": 1}, metadata={"overload": False})
        report = oracle.audit_case(case)
        self.assertFalse(report.ok)
        self.assertTrue(any("unexpected nonzero drops" in e for e in report.errors), report.errors)

    def test_mutation_overload_true_with_zero_drops_fails(self) -> None:
        case = make_single_flow_case(drops={"0": 0}, metadata={"overload": True})
        report = oracle.audit_case(case)
        self.assertFalse(report.ok)
        self.assertTrue(any("overload is true" in e for e in report.errors), report.errors)

    def test_mutation_replay_same_lane(self) -> None:
        payload = b"abcdef"
        f0 = encode_frame(0, 0, payload)
        case = {
            "expected": {"0": payload.hex()},
            "edges": {"0": bytes_to_edges(f0 + f0)},
            "drops": {"0": 0},
            "metadata": {},
        }
        report = oracle.audit_case(case)
        self.assertFalse(report.ok)
        self.assertTrue(any("duplicate/replayed" in e for e in report.errors), report.errors)

    def test_mutation_replay_across_lanes(self) -> None:
        payload = b"abcdef123456"
        f0 = encode_frame(0, 0, payload[:6])
        f1 = encode_frame(0, 1, payload[6:])
        case = {
            "expected": {"0": payload.hex()},
            "edges": {
                "0": bytes_to_edges(f0 + f1),
                "1": bytes_to_edges(f0),
            },
            "drops": {"0": 0},
            "metadata": {},
        }
        report = oracle.audit_case(case)
        self.assertFalse(report.ok)
        self.assertTrue(any("duplicate/replayed" in e for e in report.errors), report.errors)

    def test_ambiguity_rejects_4096_chunks(self) -> None:
        chunks = [bytes([i & 0xFF]) for i in range(4096)]
        payload = b"".join(chunks)
        stream = b"".join(encode_frame(0, seq, ch) for seq, ch in enumerate(chunks))
        case = {
            "expected": {"0": payload.hex()},
            "edges": {"0": bytes_to_edges(stream, start_cycle=0, step=1)},
            "drops": {"0": 0},
            "metadata": {"name": "ambiguous_4096"},
        }
        report = oracle.audit_case(case)
        self.assertFalse(report.ok)
        self.assertTrue(any("ambiguous" in e for e in report.errors), report.errors)


class TestAggPinAuditStrictMalformedAndUnknown(unittest.TestCase):
    def test_empty_data_cases_fail(self) -> None:
        # Empty expected dict
        case = make_single_flow_case()
        case["expected"] = {}
        self.assertFalse(oracle.audit_case(case).ok)

        # Empty expected hex string
        case = make_single_flow_case()
        case["expected"] = {"0": ""}
        self.assertFalse(oracle.audit_case(case).ok)

        # Empty edges dict
        case = make_single_flow_case()
        case["edges"] = {}
        self.assertFalse(oracle.audit_case(case).ok)

        # All ports have zero edges
        case = make_single_flow_case()
        case["edges"] = {"0": [], "1": []}
        report = oracle.audit_case(case)
        self.assertFalse(report.ok)
        self.assertTrue(any("zero rising SCK edges" in e for e in report.errors), report.errors)

        # Empty cases list
        reports = oracle.audit_document({"cases": []})
        self.assertEqual(len(reports), 1)
        self.assertFalse(reports[0].ok)

    def test_unknown_flows_rejected(self) -> None:
        # Unknown flow on wire
        case = make_single_flow_case(flow=0)
        extra_stream = encode_frame(5, 0, b"rogue")
        case["edges"]["1"] = bytes_to_edges(extra_stream)
        report = oracle.audit_case(case)
        self.assertFalse(report.ok)
        self.assertTrue(any("unknown flow 5" in e for e in report.errors), report.errors)

        # Unknown flow in drops
        case2 = make_single_flow_case(flow=0, drops={"0": 0, "4": 0})
        report2 = oracle.audit_case(case2)
        self.assertFalse(report2.ok)
        self.assertTrue(any("unknown flow 4" in e for e in report2.errors), report2.errors)

    def test_malformed_hex_and_keys_rejected(self) -> None:
        # Uppercase hex
        case = make_single_flow_case(payload=b"\xab\xcd")
        case["expected"]["0"] = "ABCD"
        self.assertFalse(oracle.audit_case(case).ok)

        # Odd-length hex
        case = make_single_flow_case(payload=b"\xab")
        case["expected"]["0"] = "abc"
        self.assertFalse(oracle.audit_case(case).ok)

        # Illegal flow ID key
        case = make_single_flow_case()
        case["expected"] = {"8": "aa"}
        self.assertFalse(oracle.audit_case(case).ok)

        # Illegal port key (leading zero)
        case = make_single_flow_case()
        case["edges"] = {"01": case["edges"]["0"]}
        self.assertFalse(oracle.audit_case(case).ok)

    def test_malformed_edges_and_metadata_rejected(self) -> None:
        # Non-monotonic cycle
        case = make_single_flow_case()
        case["edges"]["0"][5][0] = case["edges"]["0"][4][0]
        report = oracle.audit_case(case)
        self.assertFalse(report.ok)
        self.assertTrue(any("strictly greater" in e for e in report.errors), report.errors)

        # Illegal mosi value
        case = make_single_flow_case()
        case["edges"]["0"][0][1] = 2
        self.assertFalse(oracle.audit_case(case).ok)

        # Bool mosi value rejected
        case = make_single_flow_case()
        case["edges"]["0"][0][1] = True
        self.assertFalse(oracle.audit_case(case).ok)

        # Negative cycle rejected
        case = make_single_flow_case()
        case["edges"]["0"][0][0] = -1
        self.assertFalse(oracle.audit_case(case).ok)

        # Non-bool metadata.overload rejected
        case = make_single_flow_case(metadata={"overload": "true"})
        self.assertFalse(oracle.audit_case(case).ok)

        # Missing required key
        case = make_single_flow_case()
        del case["drops"]
        self.assertFalse(oracle.audit_case(case).ok)

    def test_cli_failure_exit_code(self) -> None:
        bad_case = make_single_flow_case()
        bad_case["edges"]["0"][27][1] ^= 1
        with tempfile.TemporaryDirectory() as tmp:
            bad_path = Path(tmp) / "bad.json"
            bad_path.write_text(json.dumps(bad_case), encoding="utf-8")
            proc = subprocess.run(
                [sys.executable, str(TOOLS_DIR / "agg_pin_audit.py"), str(bad_path)],
                capture_output=True,
                text=True,
                check=False,
            )
            self.assertEqual(proc.returncode, 1)
            self.assertIn("[FAIL]", proc.stdout)

            # Nonexistent file
            missing_proc = subprocess.run(
                [sys.executable, str(TOOLS_DIR / "agg_pin_audit.py"), str(Path(tmp) / "nope.json")],
                capture_output=True,
                text=True,
                check=False,
            )
            self.assertEqual(missing_proc.returncode, 1)


if __name__ == "__main__":
    unittest.main()
