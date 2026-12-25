"""Score the agg10 704-byte stress traces from the source and RTL handshakes.

Example: python tools/agg_saturation.py raw.json framed.json [--gates GATE_DIR]
Input files may each contain multiple cases. A gate replay must match the RTL
edge-for-edge, not just produce an ordered subset of the transmitted data.
"""
import argparse
from hashlib import sha256
import json
from pathlib import Path
from random import Random

from agg_pin_audit import audit_case, crc16_ccitt_false


def check(ok, message):
    if not ok:
        raise ValueError(message)


def case_from(path, name):
    cases = json.loads(path.read_bytes())['cases']
    case, = [c for c in cases if c['metadata']['case'] == name]
    return case


def verify_output(case, expected, tier, div, gaps):
    m = case['metadata']
    check(m['tier'] == tier and m['host_div'] == div and m['clock_hz'] == 50_000_000,
          'wrong simulation tier or clock')
    check(case['expected'] == {'0': expected.hex()}, 'captured payload disagrees with accepted pushes')
    check(m['overload'] is True and case['drops'] == {'0': 15}, 'missing saturation')
    result = audit_case(case)
    check(result.ok, '; '.join(result.errors))
    status = m['host_reads']['release']
    check(status['drops'] == [15, 0, 0, 0, 0, 0] and
          [x & 16 for x in status['status']] == [16, 0, 0, 0, 0, 0], 'incorrect overrun flags')
    check(status['sent'] == [len(expected)] and status['seq'] == [result.total_chunks]
          and status['fill'] == [0] * 6 and status['alloc'] == 2, 'drain mismatch')
    check(all(status[k] == [0] * 6 for k in ('rx_dup', 'rx_crc_err', 'rx_flow_err'))
          and status['rx_gap'] == [min(15, gaps), 0, 0, 0, 0, 0], 'parser errors')
    # A single flow can use just one of its two eligible outputs. Capture
    # both, including the empty lane, so a gate replay must match routing.
    check(set(case['edges']) == {'3', '4'}, 'expected both output observations')
    return {p: [[t - m['traffic_start_cycle'], b] for t, b in edges]
            for p, edges in case['edges'].items()}


def score(case, gate=None):
    m = case['metadata']
    check(m['case'] in ('overflow_framed', 'overflow_raw'), 'wrong test')
    framed = m['case'] == 'overflow_framed'
    div = m['host_div']
    check(div in (8, 50), 'unexpected divider')
    rng = Random(43)
    source = bytes(rng.randrange(256) for _ in range(704))
    check(m['offered']['hex'] == source.hex(), 'wrong workload')
    if framed:
        line = bytes.fromhex(m['inputs']['0']['line_hex'])
        check(len(line) == 44 * 21, 'wrong input framing')
        for seq in range(44):
            block = line[21 * seq:21 * (seq + 1)]
            check(block[:3] == bytes((15, seq, 0)) and block[3:-2] == source[16 * seq:16 * (seq + 1)]
                  and crc16_ccitt_false(block[:-2]) == int.from_bytes(block[-2:], 'little'),
                  f'bad input chunk {seq}')
    attempts = m['attempts']
    check(len(attempts) == len(source), 'missing or extra queue requests')
    # 40 lead clocks + 98 to each LOOP. Each framed block also carries
    # a three-byte header before payload and two CRC bytes after it.
    for i, (t, b, ready) in enumerate(attempts):
        offset = i + (3 + 5 * (i // 16) if framed else 0)
        check(t - m['traffic_start_cycle'] == 138 + 100 * offset,
              f'payload {i}: wrong sampling phase')
        check(b == source[i] and ready in (0, 1), f'payload {i}: wrong byte or ready')
    step = 16 if framed else 1
    accepted = [i // step for i in range(0, len(source), step)
                if all(ready for _, _, ready in attempts[i:i + step])]
    expected = b''.join(source[i * step:(i + 1) * step] for i in accepted)
    check(0 < len(expected) < len(source), 'expected partial delivery')
    first_loss = next(i for i in range(len(source) // step) if i not in accepted)
    check(accepted[-1] > first_loss, 'no recovery during overload')
    gaps = sum(b != a + 1 for a, b in zip([-1] + accepted, accepted)) if framed else 0
    rejected = sum(not ready for _, _, ready in attempts)
    check(rejected >= 15, 'too few rejections for saturated DROPS')
    edges = verify_output(case, expected, 'rtl', div, gaps)
    if gate is not None:
        gm = gate['metadata']
        check(gm['case'] == m['case'] and gm['offered'] == m['offered'] and not gm['attempts'],
              'wrong gate workload')
        if framed:
            check(gm['inputs']['0']['line_hex'] == line.hex(), 'wrong gate input framing')
        check(verify_output(gate, expected, 'gate', div, gaps) == edges, 'gate waveform mismatch')
    return dict(host_div=div, source_sha256=sha256(source).hexdigest(),
                offered=len(source), verified_pushes=len(attempts), rejected_pushes=rejected,
                rolled_back_bytes=len(source) - len(expected) - rejected,
                delivered=len(expected), lost=len(source) - len(expected),
                accepted_prefix=first_loss * step, post_loss_bytes=len(expected) - first_loss * step,
                output_sha256=sha256(expected).hexdigest(), edges={p: len(e) for p, e in edges.items()},
                drops=15, overrun=True, input_gaps=gaps, input_crc_errors=0,
                gate_edges_matched=True if gate is not None else None)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('raw', type=Path)
    parser.add_argument('framed', type=Path)
    parser.add_argument('--gates', type=Path, help='agg_gates.py --trial pressure directory')
    args = parser.parse_args()
    results = {}
    for name, path, test in [('overflow_raw', args.raw, 'raw_stress'),
                             ('overflow_framed', args.framed, 'overflow_stress')]:
        gate = None
        if args.gates:
            gl_path = args.gates / f'{test}.capture.json'
            gate = case_from(gl_path, name)
        row = score(case_from(path, name), gate)
        row['rtl_capture_sha256'] = sha256(path.read_bytes()).hexdigest()
        if args.gates:
            row['gate_capture_sha256'] = sha256(gl_path.read_bytes()).hexdigest()
        results[name] = row
    check(len({v['host_div'] for v in results.values()}) == 1, 'mixed dividers')
    if args.gates:
        results['netlist_sha256'] = sha256((args.gates / 'gate_level_netlist.v').read_bytes()).hexdigest()
    print(json.dumps(results, indent=2))


if __name__ == '__main__':
    main()
