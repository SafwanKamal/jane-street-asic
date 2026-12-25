"""Score the agg14 candidate's frozen RTL, proofs and optional gate trials.

python3 tools/agg_phase_report.py ~/agg14-work/shared3 ~/jane-street-asic/agg14-shared3
Add --gates synth or --gates routed only after both corresponding trials finish.
"""
import argparse
import json
from pathlib import Path
import re

from agg_pin_audit import audit_case
from agg_transaction_report import digest, passed, require
from agg_primitive_report import mapping

CASES = {'phases': ('mixed_width_turnaround', 'reselect', 'phase_poll', 'phase_rejection'),
         'framed_phases': ('standard', 'open_words', 'open_failures')}


def observations(name, capture):
    if name == 'phase_poll':
        polls = capture['metadata']['polls']
        require(polls >= 4 and capture['expected'] == {'2':'c702'*polls}, 'wrong polling data')
        decoded = audit_case(capture)
        require(decoded.ok and not decoded.total_drops, f'bad routed stream: {decoded.errors}')
        return dict(polls=polls, bytes=decoded.total_bytes, chunks=decoded.total_chunks,
                    drops=decoded.total_drops, edges=len(capture['edges']['3']))
    if name == 'phase_rejection':
        require(capture['refused'] == 4 and capture['locked'], 'configuration lock')
        return dict(refused=4, locked=True)
    address_read = ['START',144,'A',5,'A','START',145,'A',18,'A',52,'A',165,'N','STOP']
    expected = {
        'standard': [address_read,address_read,['START',144,'N','STOP']],
        'open_words': [[['START',144,'A',0xabc,'A','START',145,'A',0xf01,'A',0x6ab,'A',0x123,'N','STOP'],'010fab062301'],
                       [['START',0x16,'A',0xcabd,'A',2,'N','STOP'],'bdca02'],
                       [['START',1,'A',0x9ba7,'A',1,'N','STOP'],'01']],
        'open_failures': [[2,['START',144,'A',0xabc,'N','STOP']],[3,['START']]],
        'mixed_width_turnaround': [[m,m//2,[[37,[0]*5]],'310b7a0405'] for m in range(4)],
        'reselect': [[[[48,[0]*3]],'1a54fe530190'],[[[28,[0]*4]],'172401']],
    }
    require(capture['trace'] == expected[name], f'unexpected {name} trace')
    return capture['trace']


def score(snapshot, build, tier):
    root = Path(__file__).resolve().parents[1]
    prefix = ''.join(f'`define FABRIC_{flag}\n' for flag in
                     ('IHP_SRAM','LONG','STREAM_RX','SHARED_STORE','BANKS'))
    source_hashes = {}
    for path in (build/'src').glob('*.v'):
        if not path.read_text().startswith(prefix):
            continue
        original = snapshot/'src'/path.name
        require(path.read_text() == prefix + original.read_text() and
                original.read_text() == (root/'src'/path.name).read_text(), f'RTL mismatch: {path.name}')
        source_hashes[path.name] = digest(original)
    require(len(source_hashes) == 11 and 'agg_link.v' in source_hashes, 'missing physical source')
    mapped = mapping(build)
    old = mapping(build.parent/'agg13a')
    proof_logs = {}
    for proof in ('agg_transaction','agg_rx','agg_headers','host_swap','dispatch','alloc_policy','agg_native','agg_phase_safety'):
        file = snapshot/f'proof-{proof}.log'
        verdict = 'Equivalence successfully proven!' if proof=='agg_native' else 'Induction step proven: SUCCESS!'
        require(verdict in file.read_text(), f'missing proof: {proof}')
        proof_logs[proof] = digest(file)
    compare = (snapshot/'agg_link_compare.log').read_text()
    clocks = [int(n) for n in re.findall(r': (\d+) equal clocks',compare)]
    require(len(clocks)==4 and sum(clocks)==6578013 and compare.count('\ncaught ')==19 and
            '22 legacy pin-level tests pass' in compare and 'PASS (agg_link_compare)' in compare,
            'native tests or mutations incomplete')
    matrix = (snapshot/'agg_phase_matrix.log').read_text()
    require('PASS trials=1538 rejected=127 max_extra=0' in matrix and 'PASS (agg_phase_matrix)' in matrix,
            'profile matrix incomplete')
    gates_hash = None
    if tier:
        nl = (build/'runs/wokwi'/('06-yosys-synthesis' if tier=='synth' else 'final/nl')/'tt_um_safwankamal_agg.nl.v')
        gates_hash = digest(nl)
    results = {}
    for trial, names in CASES.items():
        module = 'test_agg_'+trial
        rtl = snapshot/'sim_build'/('agg_'+trial+'-div50')
        require(passed(rtl/'results.xml',module) == sorted(names), 'bad RTL set')
        if tier:
            gate = snapshot/f'{tier}-{trial}'
            summary=(gate/'summary.txt').read_text().splitlines()
            require(summary[1:3]==[gates_hash,'DIV=50'] and digest(gate/'gate_level_netlist.v')==gates_hash,
                    'wrong netlist or divider')
            require(summary[-1]==f'TESTS={len(names)} PASS={len(names)} FAIL=0', 'gate trial incomplete')
            for helper in (module+'.py','test_agg_transaction.py','test_agg.py','live/phases.py','live/transactions.py'):
                src = snapshot/helper if '/' in helper else snapshot/'test'/helper
                require(digest(src) == digest(gate/helper), f'peer mismatch {helper}')
        for name in names:
            raw = json.loads((rtl/f'{name}.json').read_text())
            require(raw.pop('tier')=='rtl' and raw['host_div']==50, 'wrong RTL capture')
            results[name] = dict(observed=observations(name, raw), rtl_sha256=digest(rtl/f'{name}.json'))
            if tier:
                require(passed(gate/f'{name}.xml',module) == [name], f'bad gate XML {name}')
                cap = gate/f'{name}.capture.json'
                digital = json.loads(cap.read_text())
                require(digital.pop('tier')=='gate' and raw==digital, f'gate mismatch {name}')
                results[name]['gate_sha256']=digest(cap)
    return dict(scope='DIV=50 digital peers and mapped area. No SDF, board measurements or physical signoff.',
                gate_tier=tier, gate_netlist_sha256=gates_hash, mapped=mapped, baseline=old,
                rtl=source_hashes, proof_log_sha256=proof_logs, legacy_clocks=sum(clocks),
                legacy_mutants=19, matrix=dict(total=1538,rejected=127,max_extra_clocks=0), trials=results)


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('snapshot',type=Path)
    parser.add_argument('build',type=Path)
    parser.add_argument('--gates',choices=('synth','routed'))
    opts=parser.parse_args()
    print(json.dumps(score(opts.snapshot,opts.build,opts.gates),indent=2))
