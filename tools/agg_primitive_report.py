"""Audit agg13 mapping, block controls, induction and UART RTL trials.

Run in WSL: python3 tools/agg_primitive_report.py ~/jane-street-asic ~/agg13-work
This compares the frozen probe3 evidence with this checkout's hardware, not
any later edits to the live host. Gate trials are scored separately.
"""
import argparse
from decimal import Decimal
import hashlib
import json
from pathlib import Path
import re
from xml.etree import ElementTree


def check(ok, message):
    if not ok:
        raise ValueError(message)


def digest(file):
    return hashlib.sha256(file.read_bytes()).hexdigest()


def mapping(build):
    run = build / 'runs/wokwi'
    step, = run.glob('*-yosys-synthesis')
    netlist, = step.glob('*.nl.v')
    text = (step / 'yosys-synthesis.log').read_text()
    area = re.findall(r"Chip area for module .*tt_um_safwankamal_agg': ([0-9.]+)", text)[-1]
    check('Breaking loop using new signal' not in text, f'combinational loop in {build}')
    verilog = netlist.read_text()
    count = len(re.findall(r'(?m)^\s*sg13cmos5l_dfrbpq_1\s+', verilog))
    srams = verilog.count('RM_IHPSG13_1P_256x16_c2_bm_bist ')
    check(count > 0 and srams == 6, f'check memory or FF names in {build}')
    return dict(area_um2=area, reset_flip_flops=count, srams=srams, nl_sha256=digest(netlist))


def passed(path, module, expected):
    cases = []
    for case in ElementTree.parse(path).iter('testcase'):
        check(case.get('classname') == module and not any(case.find(tag) is not None
              for tag in ('error', 'failure', 'skipped')), f'bad result in {path}')
        cases.append(case.get('name'))
    check(len(cases) == len(set(cases)) == expected, f'incomplete {path}')
    return sorted(cases)


def collect(base, work):
    root = Path(__file__).resolve().parents[1]
    probe = work / 'probe3'
    rtl = {}
    prefix = ''.join(f'`define FABRIC_{flag}\n' for flag in
                     ('IHP_SRAM','LONG','STREAM_RX','SHARED_STORE','BANKS'))
    for name in ('agg_link', 'agg_steps', 'agg_transaction', 'agg_top', 'port_ctl', 'port_store',
                 'dispatch', 'wire_engine', 'port_pins', 'wide_out', 'host_port'):
        f = Path('src') / (name + '.v')
        check((probe/f).read_text() == (root/f).read_text() and
              prefix + (probe/f).read_text() == (base/'agg13a'/f).read_text(), f'RTL mismatch: {name}')
        rtl[name] = digest(probe/f)
    maps = {name: mapping(base/name) for name in ('agg12b','agg13-probe1','agg13-probe2','agg13-probe3','agg13a')}
    check(maps['agg13a'] == maps['agg13-probe3'], 'build does not reproduce probe3')
    area = Decimal(maps['agg13a']['area_um2'])
    baseline = Decimal(maps['agg12b']['area_um2'])
    log = (probe/'agg_link_compare.log').read_text()
    cycles = {role: int(n) for role,n in re.findall(r'^(\w+ (?:controller|target)): (\d+) equal clocks',log,re.M)}
    mutants = re.findall(r'^caught (\S+) in ',log,re.M)
    check(len(cycles) == 4 and min(cycles.values()) >= 1_600_000, 'incomplete lockstep')
    check(len(set(mutants)) == 19 and '22 legacy pin-level tests pass' in log and
          'PASS (agg_link_compare)' in log, 'missing comparison or mutant results')
    proofs = {}
    for name in ('agg_transaction','agg_rx','agg_headers','host_swap','dispatch','alloc_policy'):
        f = probe/f'proof-{name}.log'
        check('Induction step proven: SUCCESS!' in f.read_text(), f'proof failed: {name}')
        proofs[name] = digest(f)
    tests = {}
    for target,n in [('agg_steps',4), ('agg_shift',2), ('agg_transaction',7),
                     ('agg',10), ('agg_heldout',4), ('agg_ls_token',1)]:
        tests[target] = passed(probe/'sim_build'/target/'results.xml', 'test_'+target,n)
    capture = probe/'sim_build/agg_steps/pulse_response.json'
    data = json.loads(capture.read_text())
    check(data['host_div'] == 8 and data['tier'] == 'rtl', 'wrong pulse trial')
    check(data['trace'] == [[83,172,[[4,353]]*4,'ca'],[198,57,[[4,353]]*4,'63'],[82,255,[],'4a']],
          'wrong pulse behavior')
    block = work/'reply'
    for name, expected in rtl.items():
        check(digest(block/'src'/f'{name}.v') == expected, 'block test RTL mismatch')
    sweep = work/'reply-final'
    sources = ('src/agg_steps.v', 'test/agg_reply_tb.v', 'test/targets/agg_reply.py', 'live/steps.py')
    for f in sources:
        check(digest(sweep/f) == digest(root/f), f'pulse sweep source mismatch: {f}')
    responses = {}
    for name, mode in [('reply',0), ('soak',1)]:
        text = (sweep/f'{name}.log').read_text()
        rows = [line for line in text.splitlines() if line.startswith('PASS bytes=')]
        expected = ('PASS bytes=256 even=128 odd=128 clamped=512 unclamped=512 '
                    'silent_odd=1024 clamp_lat=4..4 width=353..353 release=357..357 neg=8 '
                    f'full_timeout={mode} cycles=')
        check('FAIL' not in text and len(rows) == 1 and rows[0].startswith(expected),
              f'unverified conditional responses in {name}')
        check(int(rows[0][len(expected):]) >= 2_000_000 + mode * 2**21, f'short sweep: {name}')
        responses[name] = rows[0]
    polling = (block/'poll.log').read_text().splitlines()[:4]
    check(polling == [f'PASS stalled polling period={n}' for n in (0,1,255)] +
          ['PASS error suppression and role rejection'], 'unverified queue stall')
    native = probe/'sim_build/agg_transaction-div50'
    reference = work.parent/'agg12-work/b/rtl/sim_build/agg_transaction-div50'
    native_cases = passed(native/'results.xml', 'test_agg_transaction', 7)
    check(native_cases == passed(reference/'results.xml', 'test_agg_transaction', 7), 'wrong reference tests')
    check(digest(probe/'test/test_agg_transaction.py') == digest(reference.parent.parent/'test/test_agg_transaction.py'),
          'native peer changed')
    matched = {}
    for case in native_cases:
        f = case + '.json'
        check(digest(native/f) == digest(reference/f), f'legacy capture differs: {case}')
        matched[case] = digest(native/f)
    scripts = probe/'sim_build/agg_steps-div50'
    check(passed(scripts/'results.xml','test_agg_steps',4) == tests['agg_steps'], 'wrong program tests')
    for case in tests['agg_steps']:
        f = case + '.json'
        before = json.loads((capture.parent/f).read_text())
        after = json.loads((scripts/f).read_text())
        check(before.pop('host_div') == 8 and after.pop('host_div') == 50 and before == after,
              f'program capture differs: {case}')
    humidity = work/'humidity1'
    for name,expected in rtl.items():
        check(digest(humidity/'src'/f'{name}.v') == expected, 'sensor RTL mismatch')
    sensor = humidity/'sim_build/agg_humidity-div50'
    passed(sensor/'results.xml', 'test_agg_humidity', 1)
    trace = json.loads((sensor/'humidity.json').read_text())
    check(trace == dict(host_div=50, tier='rtl', trace=[
        [1228820,'022b00f320',[55.5,24.3]], [1228820,'02a680365e',[67.8,-5.4]],
        [1228820,'022b00f321',None]]), 'wrong sensor request, samples or host validation')
    return dict(scope='Pre-placement synthesis and functional RTL. No extracted timing, DRC, gate simulation or board qualification.',
                mapping=maps, delta_um2=str(area-baseline), delta_percent=round(float(100*(area/baseline-1)),5),
                rtl_sha256=rtl, lockstep_clocks=cycles, legacy_tests=22, detected_mutants=mutants,
                induction_log_sha256=proofs, rtl_div8=tests, pulse_capture_sha256=digest(capture),
                native_div50_matching_agg12b_sha256=matched, programs_matched_div8_div50=tests['agg_steps'],
                timed_reply_standalone=responses, reply_inputs_sha256={f:digest(sweep/f) for f in sources},
                polling_boundary=polling,
                pulse_trace=data['trace'], humidity_div50=trace,
                humidity_peer_sha256=digest(humidity/'test/test_agg_humidity.py'),
                humidity_program_source_sha256=digest(humidity/'live/steps.py'))


if __name__ == '__main__':
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('base', type=Path)
    p.add_argument('work', type=Path)
    args = p.parse_args()
    print(json.dumps(collect(args.base, args.work), indent=2))
