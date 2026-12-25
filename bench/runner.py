"""AGG14 instrument: isolated RTL runs, independent pin scoring, no hardware access."""
import argparse
import hashlib
import json
import math
from pathlib import Path
import shutil
import subprocess
import sys
import uuid
from datetime import datetime, timezone

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from examples.uart.receiver import receive_stream
from live.protocol import packet, parse
from programs import assemble, drive, sense
from tools.agg_pin_audit import audit_case, reconstruct_lane_bytes, parse_lane_frames

CLOCK = 50_000_000
SEED = 0x53
STORE = ROOT / 'sim_build' / 'bench-runs'
CHIP = ['src/' + n + '.v' for n in 'agg_top agg_mac agg_link agg_steps agg_transaction port_ctl wire_engine port_store dispatch host_port port_pins wide_out'.split()]
RTL = CHIP + ['demo/mmcm_sim.v', 'bench/nexys_bench.v', 'bench/fixture.v', 'bench/tb.v']
INPUTS = RTL + ['bench/runner.py', 'examples/uart/receiver.py', 'live/protocol.py', 'programs.py', 'tools/agg_pin_audit.py']
DEFINES = ['-D' + n for n in 'FABRIC_LONG FABRIC_STREAM_RX FABRIC_BANKS FABRIC_SHARED_STORE AGG_SENSOR_FIXTURE'.split()]
POLICIES = ['DRR', 'Urgency', 'AUTO']
SCENARIOS = {'pressure-' + name.lower(): (6, i) for i, name in reversed(list(enumerate(POLICIES)))}
SCENARIOS.update({f'fan-{i}-{6-i}': (i, 2) for i in range(1, 6)})


def now():
    return datetime.now(timezone.utc).isoformat(timespec='seconds')


def digest(root=ROOT):
    h = hashlib.sha256()
    for f in INPUTS:
        h.update(f.encode() + b'\0' + hashlib.sha256((root / f).read_bytes()).digest())
    return h.hexdigest()


def inventory():
    enabled = all(shutil.which(exe) for exe in ('iverilog', 'vvp'))
    rows = []
    for key, (mode, policy) in SCENARIOS.items():
        mixed = mode == 6
        rows.append(dict(id=key, mode='rtl', available=enabled, reason='' if enabled else 'Install Icarus Verilog and vvp',
                         name=POLICIES[policy] + ' · throttle' if mixed else f'{mode} → {6-mode} · burst',
                         group='Congestion & recovery' if mixed else 'Six-port routing', expected_bytes=420 if mixed else 64*mode,
                         description=('5 / 2.5 / 1.25 MBd UART into two outputs. Throttle port 3 for 480 µs, then drain. Read policy before, during and after.' if mixed else
                                      '64 bytes per 5 MBd UART source. AUTO policy, equal-speed outputs. Includes the last frame CRC and drain.') + ' Simulated Nexys fixture, 1 MBd control link.'))
    for key, name, reason in [('nexys', 'Nexys · loopback', 'Bitstream and hardware session required'),
                              ('sensors', 'Onboard sensors', 'Native ADXL362 and ADT7420 only'),
                              ('pico', 'Pico 2 · external peer', 'Peer firmware and wiring not verified')]:
        rows.append(dict(id=key, name=name, group='Hardware', mode='board', available=False, reason=reason,
                         description='Reserved for a separately authorized physical test. No device access in this runner.', expected_bytes=None))
    return rows


def plan(mode):
    n = 3 if mode == 6 else mode
    lengths = [240,120,60] if mode == 6 else [64]*n
    periods = [10,20,40] if mode == 6 else [10]*n
    outputs = {3:2,4:5} if mode == 6 else {p:2 for p in range(n,6)}
    return lengths, periods, outputs


def commands(mode, policy):
    lengths, periods, outputs = plan(mode)
    reqs = []

    def add(label, op, payload=b'', count=0, delay=0):
        reqs.append((label, packet((len(reqs)+1) % 256, op, payload), count, delay))

    def write(addr, data):
        add('', 1, bytes([addr]) + bytes(data))

    def read(label, addr, count, delay=0):
        add(label, 2, bytes([addr,count]), count, delay)

    def load(p, code, control):
        write(0x38+p, [control])
        for i in range(0,len(code),4):
            write(0xa0+8*p, code[i:i+4])

    add('id', 0, count=4)
    write(0x0f, [0xa5])
    read('fixture', 0x40, 4)
    write(0x0f, [0])
    roles = [0]*6
    for p, period in enumerate(periods):
        load(p, receive_stream(CLOCK//period, qualify=False).image, 2)
        roles[p] = 0xa1 | p << 2
    for p, half in outputs.items():
        load(p, assemble([sense('wait',1024,bit=1), drive('0',half,aux=2),
                          *[drive('msb',half,aux=0),drive('msb',half,aux=1,shift=True)]*8,
                          drive('0',half,aux=0),drive('0',half,aux=2)]), 1)
        write(p, [8])
        write(0x18+p, [(1<<len(lengths))-1])
        roles[p] = 0x83
    for p, role in enumerate(roles):
        if p < len(lengths):
            write(0x20+p, [16])
        write(0x10+p, [role])
    write(0x2b,[policy])
    write(0x0b,[SEED])
    read('idle',0x2b,1)
    write(0x0e,[mode])
    read('busy',0x2b,1,3000)
    read('after',0x2b,1,120000)
    read('drops',0x80,6)
    read('fill',0x48,6)
    read('sent',0x60,len(lengths)*2)
    read('host',0x50,2)
    write(0x0f,[0xa5])
    read('state',0x40,11)
    read('counts',0x52,10)
    write(0x0c,[0,min(outputs)])
    read('sample',0x80,4)
    write(0x0f,[0])
    read('restored',0xf0,4)
    return reqs


def simulate(work, mode, policy, div=50):
    reqs = commands(mode,policy)
    (work/'commands.txt').write_text(''.join(f'{delay} {len(pkt)} {count+7} {pkt.hex(" ")}\n' for _,pkt,count,delay in reqs))
    with (work/'compiler.log').open('w') as log:
        subprocess.run(['iverilog','-g2012','-s','tb',f'-Ptb.DIV={div}','-o','bench.vvp',*DEFINES,*RTL],
                       cwd=work, stdout=log, stderr=subprocess.STDOUT, check=True, timeout=45)
    with (work/'pins.log').open('w') as log:
        # Allow slower hosts to finish the post-drain UART and BRAM readback.
        # This wall-clock guard is independent of the 120,000-cycle test window.
        subprocess.run(['vvp','-n','bench.vvp'], cwd=work, stdout=log, stderr=subprocess.STDOUT, check=True, timeout=900)
    return decode(work/'pins.log',reqs)


def decode(path,reqs):
    edges, records = {}, {}
    changes, replies, end = [], bytearray(), []
    for line in path.read_text().splitlines():
        tok = line.split()
        if not tok:
            continue
        if tok[0] == 'R':
            replies.append(int(tok[1],16))
        elif tok[0] == 'E':
            edges.setdefault(tok[2],[]).append([int(tok[1]),int(tok[3])])
        elif tok[0] == 'I':
            changes.append([int(tok[1]),int(tok[2],16)])
        elif tok[0] == 'T':
            records.setdefault(tok[1],[]).append(int(tok[2],16))
        elif tok[0] == 'END':
            end.append(int(tok[1]))
    if end != [120000]:
        raise ValueError('Incomplete capture window')
    result = {}
    for label,pkt,count,_ in reqs:
        data = parse(bytes(replies[:count+7]),pkt[2])
        if len(data) != count:
            raise ValueError('Wrong host length')
        if label:
            result[label] = data.hex()
        del replies[:count+7]
    if replies:
        raise ValueError('Unexpected UART response bytes')
    return dict(inputs=changes, edges=edges, records=records, host=result)


def expected(mode):
    lengths, periods, _ = plan(mode)
    data = {}
    changes = {0:0x3f}
    toggles = {}
    for f,length in enumerate(lengths):
        b = (SEED + 37*f) & 255
        payload = bytearray()
        t, prev = 40, 1
        for _ in range(length):
            payload.append(b)
            for level in [0,*map(int,f'{b:08b}'[::-1]),1]:
                if prev != level:
                    toggles[t] = toggles.get(t,0) ^ (1<<f)
                t += periods[f]
                prev = level
            b = (13*b + 73) % 256
        data[str(f)] = payload.hex()
    if mode == 6:
        prev = 1
        for t in range(2000,26001):
            credit = int(t==26000 or (t-2000)%900 >= 896)
            if prev != credit:
                toggles[t] = toggles.get(t,0) ^ 8
            prev = credit
    pins = 63
    for t, mask in sorted(toggles.items()):
        pins ^= mask
        changes[t] = pins
    return data, [[k,v] for k,v in changes.items()]


def score(raw, mode, policy):
    lengths, periods, outputs = plan(mode)
    payload, changes = expected(mode)
    host = {k:bytes.fromhex(v) for k,v in raw['host'].items()}
    state = host['state']
    checks = []

    def check(name, ok, detail):
        if not ok:
            raise ValueError(f'{name}: {detail}')
        checks.append(dict(name=name,ok=True,detail=detail))

    check('Host transport', host['id']==host['restored']==b'AGG1' and host['fixture']==state[:4]==b'B14\x01'
          and host['host']==bytes(2), 'AGG1 / B14 v1 · tagged replies, CRC, monitor exit')
    check('Independent stimulus', changes==raw['inputs'], f'{sum(lengths)} UART bytes · exact symbol and credit timing')
    check('Capture status', state[4:]==bytes([0,0,0,0,0,SEED,mode]), f'Monitor flags, seed and mode: {state[4:].hex()}')
    actual = [host[k][0] for k in ('idle','busy','after')]
    check('Policy readback', actual[0]==actual[2]==policy and (actual[1]==policy if policy!=2 else actual[1] in ([3] if mode==6 else [2,3])),
          ' → '.join(map(str,actual)) + ' · idle / loaded / drained')
    drops = host['drops']
    check('Queue accounting', drops==host['fill']==bytes(6) and host['sent']==b''.join(n.to_bytes(2,'little') for n in lengths),
          f'FILL {host["fill"].hex()} · DROPS {drops.hex()} · SENT {host["sent"].hex()}')
    edges = raw['edges']
    case = dict(expected=payload,edges=edges,drops={str(f):drops[f] for f in range(len(lengths))},metadata={'overload':False})
    report = audit_case(case)
    check('Pin integrity',report.ok, '; '.join(report.errors[:3]) or f'{report.total_chunks} frames · CRC, sequence, exact source match')
    frames = []
    records = {}
    for port, observed in edges.items():
        if int(port) not in outputs:
            raise ValueError('Clock on unexpected lane '+port)
        stream, spans = reconstruct_lane_bytes(observed,port)
        pitch = 2*outputs[int(port)]
        if any(i%8 and tick-observed[i-1][0]!=pitch for i,(tick,_) in enumerate(observed)):
            raise ValueError('SCK pitch error')
        records[port] = [(end<<8)|byte for byte,(_,end) in zip(stream,spans)]
        frames.extend(parse_lane_frames(stream,port,spans))
    counts = b''.join(len(records.get(str(p),[])).to_bytes(2,'little') for p in range(1,6))
    check('Recorder cross-check', records==raw['records'] and counts==host['counts'] and
          host['sample']==records[str(min(outputs))][0].to_bytes(4,'little'),
          f'{sum(map(len,records.values()))} timestamped BRAM words vs raw pins · UART sample and counts')
    samples, delays, flows = [], [], []
    for f,length in enumerate(lengths):
        ordered = sorted((x for x in frames if x.flow==f),key=lambda x:x.seq)
        n, ready = 0, 0
        for frame in ordered:
            ready = max(ready,frame.end_cycle+1-40)
            for _ in frame.payload:
                n += 1
                delays.append(ready - 10*periods[f]*n)
            samples.append(dict(flow=f,cycle=ready,bytes=n))
        flows.append(dict(id=f,bytes=n,frames=len(ordered),drops=drops[f],errors=0))
    cycles = max(x['cycle'] for x in samples)
    if min(delays)<0 or cycles>=119960:
        raise ValueError('Noncausal or truncated result')
    metrics = dict(cycles=cycles,bytes=report.total_bytes,frames=len(frames),drops=report.total_drops,errors=0,
                   goodput_mbps=report.total_bytes*8*CLOCK/1e6/cycles,p99_us=sorted(delays)[math.ceil(.99*len(delays))-1]/50,
                   max_us=max(delays)/50,polls=None)
    return dict(metrics=metrics,flows=flows,checks=checks,samples=sorted(samples,key=lambda x:x['cycle']),
                summary='RTL · CRC-verified, in-order delivery. Latency starts at each UART stop-bit end. Includes drain.')


def job(case_id):
    if case_id not in SCENARIOS:
        raise ValueError('Unknown or disabled case')
    return dict(id=uuid.uuid4().hex, case_id=case_id, started_at=now(), status='running')


def execute(active):
    key = active['case_id']
    mode, policy = SCENARIOS[key]
    work = STORE/active['id']
    work.mkdir(parents=True,exist_ok=False)
    run = dict(active,mode='rtl',name=next(c['name'] for c in inventory() if c['id']==key),source_hash=digest(),
               clock_hz=CLOCK,host_div=50,seed=SEED,metrics={},checks=[],flows=[],samples=[])
    run['simulator'] = subprocess.run(['iverilog','-V'],capture_output=True,text=True,timeout=10,check=True).stdout.splitlines()[0]
    try:
        for f in INPUTS:
            (work/f).parent.mkdir(parents=True,exist_ok=True)
            shutil.copyfile(ROOT/f,work/f)
        if digest(work)!=run['source_hash']:
            raise ValueError('Source changed during snapshot')
        raw = simulate(work,mode,policy)
        capture = json.dumps(raw,separators=(',',':')).encode()
        (work/'capture.json').write_bytes(capture)
        run['capture_sha256'] = hashlib.sha256(capture).hexdigest()
        run.update(score(raw,mode,policy),status='passed')
    except Exception as exc:
        detail = str(exc)[:500]
        run.update(status='failed',summary=detail,checks=[dict(name='Run rejected',ok=False,detail=detail)])
    run['finished_at'] = now()
    (work/'result.tmp').write_text(json.dumps(run,indent=2),encoding='utf-8')
    (work/'result.tmp').replace(work/'result.json')
    return run


if __name__=='__main__':
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('case',choices=SCENARIOS)
    run = execute(job(ap.parse_args().case))
    print(run['id'],run['status'],run['summary'],run['metrics'])
    sys.exit(run['status']!='passed')
