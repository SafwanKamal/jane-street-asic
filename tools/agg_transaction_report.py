"""Compare DIV=50 transaction RTL and gate trial artifacts.

`python tools/agg_transaction_report.py RTL_BUILD_DIR GATE_TRIAL_DIR`
A different peer script or simulation tier cannot silently replace a capture.
This does not certify layout timing, analog signaling or hardware behavior.
"""
import argparse
import hashlib
import json
from pathlib import Path
from xml.etree import ElementTree

from agg_pin_audit import audit_case

CASES = ('spi_registers', 'i2c_registers', 'spi_peripheral', 'i2c_peripheral',
         'concurrent_bridge', 'lease_and_abort')


def require(condition, why):
    if not condition:
        raise ValueError(why)


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def passed(path, module):
    cases = []
    for test in ElementTree.parse(path).iter('testcase'):
        if test.find('skipped') is not None:
            continue
        require(test.get('classname') == module, f'wrong module in {path}')
        require(test.find('error') is None and test.find('failure') is None, f'failed case in {path}')
        cases.append(test.get('name'))
    return sorted(cases)


def score(rtl, gate, primary_six=False):
    steps = rtl.name == 'agg_steps-div50'
    module = 'test_agg_steps' if steps else 'test_agg_transaction'
    cases = CASES if primary_six else CASES + ('switched_sensors',)
    if steps:
        require(not primary_six, 'primary-six is for earlier native trials only')
        cases = ('bytecode_spi', 'bytecode_i2c', 'pulse_response', 'script_bounds')
        for file in ('live/steps.py', 'live/transactions.py', 'test_agg_transaction.py'):
            source = file if '/' in file else 'test/' + file
            require(digest(rtl.parent.parent/source) == digest(gate/file), f'different {file}')
    netlist = digest(gate/'gate_level_netlist.v')
    summary = (gate/'summary.txt').read_text().splitlines()
    require(summary[1:3] == [netlist,'DIV=50'], 'wrong netlist or divider')
    require(passed(rtl/'results.xml', module) == sorted(cases), 'wrong RTL set')
    require(summary[-1] == f'TESTS={len(cases)} PASS={len(cases)} FAIL=0', 'incomplete gate summary')
    require(digest(rtl.parent.parent/'test'/f'{module}.py') == digest(gate/f'{module}.py'),
            'mismatched peer scripts')
    results = {}
    for name in cases:
        require(passed(gate/f'{name}.xml', module) == [name], f'wrong gate case: {name}')
        r, g = rtl/f'{name}.json', gate/f'{name}.capture.json'
        raw, mapped = json.loads(r.read_text()), json.loads(g.read_text())
        require(raw.pop('tier') == 'rtl' and mapped.pop('tier') == 'gate', 'wrong tier')
        require(raw == mapped and raw['host_div'] == 50, f'{name} differs')
        results[name] = dict(rtl_sha256=digest(r), gate_sha256=digest(g))
        if name == 'concurrent_bridge':
            polls = raw['metadata']['polls']
            require(polls >= 5 and raw['expected'] == {
                '0':'112233445566'*polls,
                '1':bytes((89*i+3) & 255 for i in range(192)).hex()}, 'wrong mixed workload')
            decoded = audit_case(raw)
            require(decoded.ok, str(decoded.errors))
            results[name].update(polls=polls, total_bytes=decoded.total_bytes,
                                 frames=decoded.total_chunks, drops=decoded.total_drops,
                                 matched_output_edges=len(raw['edges']['3']))
        elif name == 'switched_sensors':
            require(raw['expected'] == {'2':'1980ad1df2'}, 'wrong switched-sensor workload')
            decoded = audit_case(raw)
            require(decoded.ok, str(decoded.errors))
            results[name].update(total_bytes=decoded.total_bytes, frames=decoded.total_chunks,
                                 drops=decoded.total_drops, matched_output_edges=len(raw['edges']['3']))
        else:
            if name == 'pulse_response':
                require([row[0] for row in raw['trace']] == [83,198,82], 'wrong challenges')
                for src, reply, pulses, rx in raw['trace']:
                    parity = src.bit_count() % 2
                    require(reply == (255 if parity else 255-src), 'wrong response')
                    require(int(rx,16) == int(f'{src:08b}'[::-1],2), 'wrong received bit order')
                    require(len(pulses) == (0 if parity else src.bit_count()) and
                            all(3 <= delay <= 5 and width == 353 for delay,width in pulses), 'bad pulses')
            elif name == 'bytecode_spi':
                require(raw['trace'] == [[['a7'],'95'], [['0b02','0506'],'7e337e33']], 'wrong shift or CALL')
            elif name == 'bytecode_i2c':
                require(raw['trace'] == [[['START',144,'A','STOP'],'90',0],
                                         [['START',144,'N','STOP'],'90',5],
                                         [['START',144,'A',5,'A','START',145,'A',166,'N','STOP'],'a6',0],
                                         [['START',144,'N','STOP'],'',1]], 'wrong ACK or STOP')
            elif name == 'script_bounds':
                require([row[1:] for row in raw['trace']] == [[0,5],[0,5],[16,6],[0,6],
                                                               [0,6],[0,0],[0,6],[1,6]], 'wrong fault')
            results[name]['observations'] = raw
    return dict(netlist_sha256=netlist, netlist_view=Path(summary[0]).parent.name,
                peer_sha256=digest(gate/f'{module}.py'),
                scope='Functional mapped models, no SDF. Matched captured results, not electrical qualification.',
                cases=results)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('rtl',type=Path)
    parser.add_argument('gate',type=Path)
    parser.add_argument('--primary-six', action='store_true', help='earlier six-case snapshot without switched_sensors')
    args = parser.parse_args()
    print(json.dumps(score(args.rtl.resolve(),args.gate.resolve(),args.primary_six),indent=2))
