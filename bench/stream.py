"""Generate and independently check a continuous three-source pin trial."""
import argparse
import hashlib
import json
import struct
from binascii import crc_hqx
from collections import Counter
from pathlib import Path
from random import Random
from runner import commands, parse, CLOCK, CHIP, ROOT

SEED = 1406989
BYTES = 1048576


def requests():
    seq = commands(3,2)
    # Same UART programs and AUTO policy as fan-3-3. Drop the fixture
    # probe/select, trigger and sample reads: these are actual ASIC pins.
    return {'setup':seq[:1]+seq[4:next(i for i,t in enumerate(seq) if t[0]=='idle')+1],
            'finish':[r for r in seq if r[0] in ('after','drops','fill','sent','host')]}


def request_text(reqs):
    return ''.join(f'0 {len(pkt)} {count+7} {pkt.hex(" ")}\n' for _,pkt,count,_ in reqs)


def prepare(folder,length=BYTES):
    need(1<=length<=16000000,'invalid per-flow size')
    folder.mkdir(exist_ok=False)
    for label,reqs in requests().items():
        (folder/(label+'.txt')).write_text(request_text(reqs))
    (folder/'stimulus.bin').write_bytes(Random(SEED).randbytes(3*length))


def need(condition,reason):
    if not condition:
        raise ValueError(reason)


def host_check(folder,length):
    raw = (folder/'host.bin').read_bytes()
    replies = {}
    for label,reqs in requests().items():
        need((folder/(label+'.txt')).read_text()==request_text(reqs),'command mismatch')
        for name,pkt,count,_ in reqs:
            reply = parse(raw[:count+7],pkt[2]); raw=raw[count+7:]
            need(len(reply)==count,'wrong host length')
            if name:
                replies[name]=reply
    need(not raw and replies['id']==b'AGG1','host framing or identity')
    need(replies['idle']==replies['after']==b'\x02','unexpected policy')
    need(replies['drops']==replies['fill']==bytes(6) and replies['host']==bytes(2),'overrun, undrained queue or transport error')
    need(struct.unpack('<3H',replies['sent'])==(length%65536,)*3,'modulo-16-bit counter mismatch')
    return {k:v.hex() for k,v in replies.items()}


def score_wire(raw,stimulus,length):
    need(len(stimulus)==length*3,'wrong source length')
    lanes = {p:bytearray() for p in range(3,6)}
    ends = {p:-1 for p in lanes}
    pending = [{} for _ in range(3)]
    sizes = [0]*3
    frames = [0]*3
    hist = Counter()
    windows = Counter()
    wire_bytes = Counter()
    previous = -1
    for tick,port,byte in struct.iter_unpack('<IBB',raw):
        need(port in lanes and previous<=tick<length*100+120000 and tick-ends[port]>=32,'clock/port violation')
        ends[port]=previous=tick
        wire_bytes[port]+=1
        buf = lanes[port];buf.append(byte)
        if len(buf)<6+(buf[0]&31):
            continue
        need(crc_hqx(buf[:-2],0xffff)==int.from_bytes(buf[-2:],'little'),'bad frame CRC')
        flow = buf[0]>>5
        need(flow<3 and not buf[2]&15,'unexpected flags or flow')
        seq = buf[1] | ((buf[2]>>4)<<8)
        gap = (seq-frames[flow])%4096
        need(gap<2048 and seq not in pending[flow],'duplicate, backward or ambiguous sequence')
        pending[flow][seq] = bytes(buf[3:-2]);buf.clear()
        # Commit only the verified, in-order prefix, after the last CRC bit.
        while frames[flow]%4096 in pending[flow]:
            payload=pending[flow].pop(frames[flow]%4096)
            start=flow*length+sizes[flow]
            need(stimulus[start:start+len(payload)]==payload and sizes[flow]+len(payload)<=length,'source mismatch')
            frames[flow]+=1
            windows[tick//5000000]+=len(payload)
            for _ in payload:
                sizes[flow]+=1
                delay=tick+1-100*sizes[flow]
                need(delay>=0,'noncausal output')
                hist[delay]+=1
    need(not any(lanes.values()) and not any(pending),'incomplete frame or missing sequence')
    need(sizes==[length]*3 and len(wire_bytes)==3,'short flow or unused lane')
    def quantile(percent):
        total=0
        for delay,n in sorted(hist.items()):
            total+=n
            if 100*total>=percent*length*3:
                return delay/50
    return dict(bytes_by_flow=sizes,frames_by_flow=frames,sequence_wraps=[n//4096 for n in frames],
                wire_bytes_by_lane=dict(sorted(wire_bytes.items())),cycles=previous+1,drain_clocks=previous+1-length*100,
                goodput_mbps=8*sum(sizes)*CLOCK/1e6/(previous+1),p50_us=quantile(50),p99_us=quantile(99),max_us=max(hist)/50,
                full_100ms_windows_bytes=[windows[i] for i in range((previous+1)//5000000)])


def verify(folder,length=BYTES):
    need(1<=length<=16000000,'invalid per-flow size')
    need((folder/'progress.log').read_text().splitlines()[-1]==f'CAPTURE COMPLETE bytes={3*length}','run incomplete')
    stim=(folder/'stimulus.bin').read_bytes()
    need(stim==Random(SEED).randbytes(3*length),'seed mismatch')
    hosts=host_check(folder,length)
    wire=(folder/'wire.bin').read_bytes()
    result=score_wire(wire,stim,length)
    paths=[folder.parent/Path(f).name for f in CHIP]+[folder/'stream.cpp']
    for path,src in zip(paths,CHIP+['bench/stream.cpp']):
        need(path.read_bytes()==(ROOT/src).read_bytes(),f'stale input {path.name}')
    return dict(scope='Continuous pin-level Verilator RTL, no FPGA, pad timing or SDF. Three 5 MBd sources, three eligible 12.5 MHz SCK lanes, AUTO. No control traffic during stimulus or drain.',
                clock_hz=CLOCK,seed=SEED,host_div=50,host=hosts,measurement=result,
                sha256={p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in paths+[folder/f for f in ('wire.bin','stimulus.bin','host.bin','setup.txt','finish.txt')]})


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('action',choices=('prepare','verify'))
    parser.add_argument('folder',type=Path)
    parser.add_argument('--per-flow',type=int,default=BYTES)
    args=parser.parse_args()
    if args.action=='prepare':
        prepare(args.folder,args.per_flow)
    else:
        print(json.dumps(verify(args.folder,args.per_flow),indent=2))
