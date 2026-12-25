#!/usr/bin/env python3
"""Independent offline pin-capture integrity oracle for agg_top framed outputs.

Wire format (from docs/aggregator-regs.md and src/port_ctl.v):
  - Per-lane SPI MOSI bits sampled MSB-first on each rising SCK edge.
  - Back-to-back framed chunks per output lane:
      hdr0 = (flow << 5) | (length - 1)    flow in 0..7, length in 1..32
      hdr1 = seq & 0xFF                    12-bit sequence low byte
      hdr2 = ((seq >> 8) << 4) | flags     12-bit sequence high nibble, flags == 0
      payload[0..length-1]
      crc_lo = crc16 & 0xFF                CRC-16/CCITT-FALSE over hdr0..hdr2+payload
      crc_hi = (crc16 >> 8) & 0xFF         init 0xFFFF, poly 0x1021, no final XOR

CLI:
  python tools/agg_pin_audit.py capture.json [more captures ...]
"""

from __future__ import annotations

import argparse
from dataclasses import dataclass, field
import json
from pathlib import Path
import re
import sys
from typing import Any

MAX_FLOW_ID = 7
MAX_CHUNK_LEN = 32
SEQ_MODULUS = 4096
MIN_FRAME_BYTES = 3 + 1 + 2  # 3-byte header + 1-byte min payload + 2-byte CRC

_PORT_KEY_RE = re.compile(r"^(?:0|[1-9][0-9]*)$")
_FLOW_KEY_RE = re.compile(r"^[0-7]$")
_LOWER_HEX_NONEMPTY_RE = re.compile(r"^(?:[0-9a-f]{2})+$")

_REQUIRED_CASE_KEYS = ("expected", "edges", "drops", "metadata")


@dataclass(frozen=True)
class Frame:
    port: str
    lane_index: int
    flow: int
    seq: int
    length: int
    flags: int
    payload: bytes
    crc_wire: int
    start_cycle: int
    end_cycle: int


@dataclass
class FlowSummary:
    flow: int
    expected_bytes: int
    received_bytes: int
    chunks: int
    drops: int
    ports: list[str] = field(default_factory=list)


@dataclass
class CaseReport:
    label: str
    ok: bool
    errors: list[str] = field(default_factory=list)
    flows: dict[str, FlowSummary] = field(default_factory=dict)
    total_chunks: int = 0
    total_bytes: int = 0
    total_drops: int = 0
    overload: bool = False

    def to_dict(self) -> dict[str, Any]:
        return {
            "label": self.label,
            "ok": self.ok,
            "errors": list(self.errors),
            "total_chunks": self.total_chunks,
            "total_bytes": self.total_bytes,
            "total_drops": self.total_drops,
            "overload": self.overload,
            "flows": {
                k: {
                    "flow": v.flow,
                    "expected_bytes": v.expected_bytes,
                    "received_bytes": v.received_bytes,
                    "chunks": v.chunks,
                    "drops": v.drops,
                    "ports": list(v.ports),
                }
                for k, v in sorted(self.flows.items(), key=lambda kv: int(kv[0]))
            },
        }


def _is_strict_int(value: Any) -> bool:
    return isinstance(value, int) and not isinstance(value, bool)


def crc16_ccitt_false(data: bytes) -> int:
    """Compute CRC-16/CCITT-FALSE (init=0xFFFF, poly=0x1021, MSB-first)."""
    crc = 0xFFFF
    for byte in data:
        for shift in range(7, -1, -1):
            bit = (byte >> shift) & 1
            msb = (crc >> 15) & 1
            crc = ((crc << 1) & 0xFFFF) ^ (0x1021 if (msb ^ bit) else 0)
    return crc


def reconstruct_lane_bytes(
    edges: Any, port: str
) -> tuple[bytes, list[tuple[int, int]]]:
    """Reconstruct MSB-first bytes and (start_cycle, end_cycle) spans for one lane."""
    if not isinstance(edges, list):
        raise ValueError(f"port {port}: edges must be a list")

    prev_cycle: int | None = None
    bits: list[int] = []
    cycles: list[int] = []
    for idx, item in enumerate(edges):
        if not isinstance(item, (list, tuple)) or len(item) != 2:
            raise ValueError(
                f"port {port}: edge[{idx}] must be a [cycle, mosi] pair"
            )
        cycle, mosi = item
        if not _is_strict_int(cycle) or cycle < 0:
            raise ValueError(
                f"port {port}: edge[{idx}] cycle must be a non-negative integer, got {cycle!r}"
            )
        if prev_cycle is not None and cycle <= prev_cycle:
            raise ValueError(
                f"port {port}: edge[{idx}] cycle {cycle} is not strictly greater than previous cycle {prev_cycle}"
            )
        if not _is_strict_int(mosi) or mosi not in (0, 1):
            raise ValueError(
                f"port {port}: edge[{idx}] mosi must be 0 or 1, got {mosi!r}"
            )
        prev_cycle = cycle
        cycles.append(cycle)
        bits.append(mosi)

    if len(bits) % 8 != 0:
        raise ValueError(
            f"port {port}: truncated bit stream ({len(bits)} rising SCK edges is not a multiple of 8)"
        )

    out = bytearray()
    byte_spans: list[tuple[int, int]] = []
    for i in range(0, len(bits), 8):
        val = 0
        for b in bits[i : i + 8]:
            val = (val << 1) | b
        out.append(val)
        byte_spans.append((cycles[i], cycles[i + 7]))

    return bytes(out), byte_spans


def parse_lane_frames(
    stream: bytes,
    port: str,
    byte_spans: list[tuple[int, int]] | None = None,
) -> list[Frame]:
    """Parse back-to-back framed chunks from a single lane's byte stream."""
    if byte_spans is not None and len(byte_spans) != len(stream):
        raise ValueError(f"port {port}: byte_spans length mismatch")

    frames: list[Frame] = []
    offset = 0
    n = len(stream)
    lane_index = 0

    while offset < n:
        remaining = n - offset
        if remaining < MIN_FRAME_BYTES:
            raise ValueError(
                f"port {port}: truncated frame at byte offset {offset} "
                f"(only {remaining} bytes left, need at least {MIN_FRAME_BYTES})"
            )

        hdr0 = stream[offset]
        hdr1 = stream[offset + 1]
        hdr2 = stream[offset + 2]

        flow = (hdr0 >> 5) & 0x07
        length = (hdr0 & 0x1F) + 1
        seq = ((hdr2 >> 4) << 8) | hdr1
        flags = hdr2 & 0x0F

        if not (1 <= length <= MAX_CHUNK_LEN):
            raise ValueError(
                f"port {port}: frame[{lane_index}] invalid length {length}"
            )

        frame_size = 3 + length + 2
        if offset + frame_size > n:
            raise ValueError(
                f"port {port}: truncated frame[{lane_index}] at byte offset {offset} "
                f"(header declares payload length {length}, need {frame_size} bytes, have {remaining})"
            )

        if flags != 0:
            raise ValueError(
                f"port {port}: frame[{lane_index}] flow {flow} seq {seq} has illegal nonzero flags 0x{flags:x}"
            )

        payload_start = offset + 3
        payload_end = payload_start + length
        payload = stream[payload_start:payload_end]

        crc_lo = stream[payload_end]
        crc_hi = stream[payload_end + 1]
        crc_wire = crc_lo | (crc_hi << 8)
        crc_calc = crc16_ccitt_false(stream[offset:payload_end])
        if crc_calc != crc_wire:
            raise ValueError(
                f"port {port}: frame[{lane_index}] flow {flow} seq {seq} CRC16 mismatch "
                f"(wire 0x{crc_wire:04x} != calc 0x{crc_calc:04x})"
            )

        if byte_spans is not None:
            start_cycle = byte_spans[offset][0]
            end_cycle = byte_spans[offset + frame_size - 1][1]
        else:
            start_cycle = 0
            end_cycle = 0

        frames.append(
            Frame(
                port=port,
                lane_index=lane_index,
                flow=flow,
                seq=seq,
                length=length,
                flags=flags,
                payload=payload,
                crc_wire=crc_wire,
                start_cycle=start_cycle,
                end_cycle=end_cycle,
            )
        )
        offset += frame_size
        lane_index += 1

    return frames


def _validate_case_inputs(
    case: Any,
) -> tuple[dict[int, bytes], dict[str, list[Any]], dict[int, int], bool, list[str]]:
    errors: list[str] = []
    if not isinstance(case, dict):
        return {}, {}, {}, False, ["case must be a JSON object"]

    missing = [k for k in _REQUIRED_CASE_KEYS if k not in case]
    if missing:
        return {}, {}, {}, False, [f"case missing required key(s): {', '.join(missing)}"]

    # Validate metadata
    metadata = case["metadata"]
    overload = False
    if not isinstance(metadata, dict):
        errors.append("metadata must be a JSON object")
    else:
        if "overload" in metadata:
            raw_overload = metadata["overload"]
            if not isinstance(raw_overload, bool):
                errors.append(
                    f"metadata.overload must be a boolean, got {type(raw_overload).__name__}"
                )
            else:
                overload = raw_overload

    # Validate expected
    raw_expected = case["expected"]
    expected: dict[int, bytes] = {}
    if not isinstance(raw_expected, dict):
        errors.append("expected must be a JSON object")
    elif len(raw_expected) == 0:
        errors.append("expected must not be empty")
    else:
        for k, v in raw_expected.items():
            if not isinstance(k, str) or not _FLOW_KEY_RE.match(k):
                errors.append(
                    f"expected has illegal flow ID key {k!r} (must be decimal '0'..'7')"
                )
                continue
            if not isinstance(v, str):
                errors.append(
                    f"expected[{k!r}] must be a lowercase hex string, got {type(v).__name__}"
                )
                continue
            if v == "":
                errors.append(f"expected[{k!r}] must not be empty")
                continue
            if not _LOWER_HEX_NONEMPTY_RE.match(v):
                errors.append(
                    f"expected[{k!r}] must be non-empty even-length lowercase hex"
                )
                continue
            expected[int(k)] = bytes.fromhex(v)

    # Validate edges container and keys
    raw_edges = case["edges"]
    edges: dict[str, list[Any]] = {}
    if not isinstance(raw_edges, dict):
        errors.append("edges must be a JSON object")
    elif len(raw_edges) == 0:
        errors.append("edges must not be empty")
    else:
        for port_key, edge_list in raw_edges.items():
            if not isinstance(port_key, str) or not _PORT_KEY_RE.match(port_key):
                errors.append(
                    f"edges has illegal port key {port_key!r} (must be canonical decimal integer)"
                )
                continue
            if not isinstance(edge_list, list):
                errors.append(f"edges[{port_key!r}] must be a list")
                continue
            edges[port_key] = edge_list

    # Validate drops
    raw_drops = case["drops"]
    drops: dict[int, int] = {}
    if not isinstance(raw_drops, dict):
        errors.append("drops must be a JSON object")
    else:
        for k, v in raw_drops.items():
            if not isinstance(k, str) or not _FLOW_KEY_RE.match(k):
                errors.append(
                    f"drops has illegal flow ID key {k!r} (must be decimal '0'..'7')"
                )
                continue
            if not _is_strict_int(v) or v < 0:
                errors.append(
                    f"drops[{k!r}] must be a non-negative integer, got {v!r}"
                )
                continue
            flow_id = int(k)
            if expected and flow_id not in expected:
                errors.append(f"drops references unknown flow {flow_id}")
                continue
            drops[flow_id] = v

    if expected.keys() - drops.keys():
        errors.append(f'Missing measured drops for flows {sorted(expected.keys() - drops.keys())}')
    return expected, edges, drops, overload, errors


def audit_case(case: Any, case_label: str = "case") -> CaseReport:
    """Audit a single pin-capture case against the agg_top wire specification."""
    expected, edges, drops, overload, errors = _validate_case_inputs(case)
    if errors:
        return CaseReport(label=case_label, ok=False, errors=errors, overload=overload)

    # Reconstruct bytes and parse frames per lane
    all_frames: list[Frame] = []
    total_edges = 0
    for port in sorted(edges.keys(), key=int):
        edge_list = edges[port]
        total_edges += len(edge_list)
        try:
            stream, byte_spans = reconstruct_lane_bytes(edge_list, port)
            lane_frames = parse_lane_frames(stream, port, byte_spans)
        except ValueError as exc:
            errors.append(str(exc))
            continue
        all_frames.extend(lane_frames)

    if total_edges == 0:
        errors.append("capture contains zero rising SCK edges (empty data)")

    if errors:
        return CaseReport(label=case_label, ok=False, errors=errors, overload=overload)

    if not all_frames:
        errors.append("capture decoded zero frames (empty data)")
        return CaseReport(label=case_label, ok=False, errors=errors, overload=overload)

    # Group frames by flow and check for unknown flows + per-lane ordering
    frames_by_flow: dict[int, list[Frame]] = {f: [] for f in expected}
    last_seq_per_port_flow: dict[tuple[str, int], int] = {}

    for frame in all_frames:
        if frame.flow not in expected:
            errors.append(
                f"port {frame.port}: frame[{frame.lane_index}] carries unknown flow {frame.flow} "
                f"(expected flows: {sorted(expected.keys())})"
            )
            continue

        lane_key = (frame.port, frame.flow)
        if lane_key in last_seq_per_port_flow:
            prev_seq = last_seq_per_port_flow[lane_key]
            if frame.seq == prev_seq:
                errors.append(
                    f"port {frame.port}: flow {frame.flow} duplicate/replayed seq {frame.seq} on same lane"
                )
            elif frame.seq < prev_seq:
                errors.append(
                    f"port {frame.port}: flow {frame.flow} out-of-order seq {frame.seq} after {prev_seq} on same lane"
                )
        last_seq_per_port_flow[lane_key] = frame.seq
        frames_by_flow[frame.flow].append(frame)

    # Per-flow reassembly, ambiguity check, duplicate/gap check, and payload comparison
    flow_summaries: dict[str, FlowSummary] = {}
    total_bytes = 0
    total_chunks = 0

    for flow in sorted(expected.keys()):
        exp_payload = expected[flow]
        flow_frames = frames_by_flow[flow]
        flow_drops = drops[flow]
        ports_used = sorted({fr.port for fr in flow_frames}, key=int)

        if not flow_frames:
            errors.append(
                f"flow {flow}: received zero frames (expected {len(exp_payload)} bytes)"
            )
            flow_summaries[str(flow)] = FlowSummary(
                flow=flow,
                expected_bytes=len(exp_payload),
                received_bytes=0,
                chunks=0,
                drops=flow_drops,
                ports=ports_used,
            )
            continue

        if len(flow_frames) >= SEQ_MODULUS:
            errors.append(
                f"flow {flow}: {len(flow_frames)} chunks reaches/exceeds 12-bit sequence modulus "
                f"({SEQ_MODULUS}); sequence wrap is ambiguous"
            )
            flow_summaries[str(flow)] = FlowSummary(
                flow=flow,
                expected_bytes=len(exp_payload),
                received_bytes=sum(fr.length for fr in flow_frames),
                chunks=len(flow_frames),
                drops=flow_drops,
                ports=ports_used,
            )
            continue

        by_seq: dict[int, Frame] = {}
        dup_seqs: list[int] = []
        for fr in flow_frames:
            if fr.seq in by_seq:
                dup_seqs.append(fr.seq)
            else:
                by_seq[fr.seq] = fr

        if dup_seqs:
            errors.append(
                f"flow {flow}: duplicate/replayed sequence number(s): {sorted(set(dup_seqs))}"
            )

        # Check contiguous sequence from 0..max_seq
        max_seq = max(by_seq.keys())
        missing_seqs = [s for s in range(max_seq + 1) if s not in by_seq]
        if missing_seqs:
            preview = missing_seqs[:8]
            suffix = "..." if len(missing_seqs) > 8 else ""
            errors.append(
                f"flow {flow}: sequence gap(s) from seq 0..{max_seq}; missing {preview}{suffix}"
            )

        if not dup_seqs and not missing_seqs:
            reassembled = b"".join(by_seq[s].payload for s in range(len(by_seq)))
            recv_len = len(reassembled)
            if reassembled != exp_payload:
                diff_idx = _first_diff_index(exp_payload, reassembled)
                errors.append(
                    f"flow {flow}: payload mismatch (expected {len(exp_payload)} bytes, "
                    f"received {recv_len} bytes, first diff at byte {diff_idx})"
                )
        else:
            recv_len = sum(fr.length for fr in flow_frames)

        total_bytes += recv_len
        total_chunks += len(flow_frames)
        flow_summaries[str(flow)] = FlowSummary(
            flow=flow,
            expected_bytes=len(exp_payload),
            received_bytes=recv_len,
            chunks=len(flow_frames),
            drops=flow_drops,
            ports=ports_used,
        )

    # Check drop / overload policy
    total_drops = sum(drops.values())
    if overload:
        if total_drops <= 0:
            errors.append(
                "metadata.overload is true, but measured drops total 0 (expected nonzero detected drops)"
            )
    else:
        if total_drops != 0:
            nonzero = {str(k): v for k, v in sorted(drops.items()) if v != 0}
            errors.append(
                f"unexpected nonzero drops in non-overload trial: {nonzero}"
            )

    return CaseReport(
        label=case_label,
        ok=len(errors) == 0,
        errors=errors,
        flows=flow_summaries,
        total_chunks=total_chunks,
        total_bytes=total_bytes,
        total_drops=total_drops,
        overload=overload,
    )


def _first_diff_index(expected: bytes, actual: bytes) -> int:
    limit = min(len(expected), len(actual))
    for i in range(limit):
        if expected[i] != actual[i]:
            return i
    return limit


def audit_document(doc: Any, source: str = "<input>") -> list[CaseReport]:
    """Audit either a single case dict or {'cases': [case, ...]}."""
    if not isinstance(doc, dict):
        return [
            CaseReport(
                label=source,
                ok=False,
                errors=["top-level JSON must be an object (single case or {'cases': [...]})"],
            )
        ]

    if "cases" in doc:
        conflicting = [k for k in _REQUIRED_CASE_KEYS if k in doc and k != "metadata"]
        if conflicting:
            return [
                CaseReport(
                    label=source,
                    ok=False,
                    errors=[
                        f"top-level object cannot mix 'cases' with single-case key(s): {', '.join(conflicting)}"
                    ],
                )
            ]
        cases = doc["cases"]
        if not isinstance(cases, list) or len(cases) == 0:
            return [
                CaseReport(
                    label=source,
                    ok=False,
                    errors=["'cases' must be a non-empty list of case objects"],
                )
            ]
        reports: list[CaseReport] = []
        for idx, case in enumerate(cases):
            name = None
            if isinstance(case, dict) and isinstance(case.get("metadata"), dict):
                raw_name = case["metadata"].get("name")
                if isinstance(raw_name, str) and raw_name.strip():
                    name = raw_name.strip()
            label = f"{source}[{idx}:{name}]" if name else f"{source}[{idx}]"
            reports.append(audit_case(case, case_label=label))
        return reports

    return [audit_case(doc, case_label=source)]


def audit_file(path: str | Path) -> list[CaseReport]:
    """Load and audit a JSON capture file."""
    p = Path(path)
    try:
        raw = p.read_text(encoding="utf-8")
    except OSError as exc:
        return [CaseReport(label=str(p), ok=False, errors=[f"failed to read file: {exc}"])]

    try:
        doc = json.loads(raw)
    except json.JSONDecodeError as exc:
        return [CaseReport(label=str(p), ok=False, errors=[f"invalid JSON: {exc}"])]

    return audit_document(doc, source=str(p))


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        description="Offline pin-capture integrity oracle for agg_top framed output streams."
    )
    parser.add_argument(
        "captures",
        nargs="+",
        help="Path(s) to JSON pin-capture files (single case or {'cases': [...]}).",
    )
    parser.add_argument(
        "--json",
        action="store_true",
        dest="as_json",
        help="Emit machine-readable JSON report to stdout.",
    )
    args = parser.parse_args(argv)

    all_reports: list[CaseReport] = []
    for capture_path in args.captures:
        all_reports.extend(audit_file(capture_path))

    all_ok = all(r.ok for r in all_reports)

    if args.as_json:
        payload = {
            "ok": all_ok,
            "cases": [r.to_dict() for r in all_reports],
        }
        print(json.dumps(payload, indent=2))
    else:
        for r in all_reports:
            status = "PASS" if r.ok else "FAIL"
            mode = "overload" if r.overload else "lossless"
            print(
                f"[{status}] {r.label} ({mode}, flows={len(r.flows)}, "
                f"chunks={r.total_chunks}, bytes={r.total_bytes}, drops={r.total_drops})"
            )
            for err in r.errors:
                print(f"  - {err}")

    return 0 if all_ok else 1


if __name__ == "__main__":
    sys.exit(main())
