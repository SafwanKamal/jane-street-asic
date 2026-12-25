"""Verify a complete eight-case run set before emitting its compact RTL report."""
import argparse
import hashlib
import json
from pathlib import Path

from check_capture import check
from runner import CLOCK, SCENARIOS, SEED, digest, decode, commands, plan


def campaign(folders):
    results = {}
    source = digest()
    for folder in folders:
        run = json.loads((folder/'result.json').read_bytes())
        key = run['case_id']
        if (key not in SCENARIOS or key in results or run['mode']!='rtl' or run['source_hash']!=source
                or run['host_div']!=50 or run['clock_hz']!=CLOCK or run['seed']!=SEED):
            raise ValueError(f'Incompatible or duplicate run: {folder.name}')
        mode,policy = SCENARIOS[key]
        raw = decode(folder/'pins.log',commands(mode,policy))
        if raw!=json.loads((folder/'capture.json').read_bytes()):
            raise ValueError(f'Capture differs from pin log: {key}')
        rejected = check(folder)
        if len(rejected)!=12:
            raise ValueError('Missing negative controls')
        metrics = run['metrics']
        if sum(plan(mode)[0])!=metrics['bytes'] or metrics['drops'] or metrics['errors']:
            raise ValueError(f'Unexpected delivery: {key}')
        results[key] = dict(simulator=run['simulator'], capture_sha256=run['capture_sha256'],
                            pins_sha256=hashlib.sha256((folder/'pins.log').read_bytes()).hexdigest(),
                            negative_controls_rejected=len(rejected),metrics=metrics,
                            policy=[int(raw['host'][k],16) for k in ('idle','busy','after')],
                            wire_bytes={p:len(xs) for p,xs in sorted(raw['records'].items())})
    if set(results)!=set(SCENARIOS):
        raise ValueError(f'Missing cases: {sorted(set(SCENARIOS)-set(results))}')
    return dict(scope='Nexys wrapper RTL simulation only, bounded bursts with drain; not physical throughput.',
                clock_hz=CLOCK, host_div=50, seed=SEED, source_hash=source,
                total_bytes=sum(r['metrics']['bytes'] for r in results.values()),
                total_frames=sum(r['metrics']['frames'] for r in results.values()),
                cases={k:results[k] for k in sorted(results)})


if __name__=='__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('folders',nargs=8,type=Path)
    args = parser.parse_args()
    print(json.dumps(campaign(args.folders),indent=2))
