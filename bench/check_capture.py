"""Rescore a real instrument run and require rejection of corrupted copies."""
import argparse
from binascii import crc_hqx
from copy import deepcopy
from hashlib import sha256
import json
from pathlib import Path
from runner import SCENARIOS, digest, score, plan


def check(folder):
    r = json.loads((folder/'result.json').read_bytes())
    raw = (folder/'capture.json').read_bytes()
    if r['source_hash']!=digest(folder) or sha256(raw).hexdigest()!=r['capture_sha256']:
        raise ValueError('Mismatched evidence')
    mode, policy = SCENARIOS[r['case_id']]
    original = json.loads(raw)
    clean = score(original,mode,policy)
    if r['status']!='passed' or any(clean[k]!=r[k] for k in clean):
        raise ValueError('Score does not match saved run')
    lane = str(min(plan(mode)[2]))
    rejected = []

    def reject(name, data, reason):
        try:
            score(data,mode,policy)
        except ValueError as e:
            if reason not in str(e):
                raise
            rejected.append(name)
        else:
            raise RuntimeError('Accepted mutant: '+name)

    for name,key,val,reason in [('loss','drops','010000000000','Queue'),('stale capture','sample','ffffffff','Recorder'),
                                ('bad fixture','fixture','00000000','Host'),('policy','after','ff','Policy')]:
        d = deepcopy(original)
        d['host'][key] = val
        reject(name,d,reason)
    for pos, name in [(5,'pitch'),(6,'partial'),(7,'overflow')]:
        d = deepcopy(original)
        state = bytearray.fromhex(d['host']['state'])
        state[pos] = 2
        d['host']['state'] = state.hex()
        reject(name,d,'Capture status')
    d = deepcopy(original)
    d['inputs'][1][0] += 1
    reject('source jitter',d,'stimulus')
    d = deepcopy(original)
    d['records'][lane][-1] ^= 256
    reject('timestamp change',d,'Recorder')
    d = deepcopy(original)
    d['edges'][lane].pop()
    reject('truncation',d,'truncated')
    d = deepcopy(original)
    edges = d['edges'][lane]
    edges[24][1] ^= 1
    reject('flipped data bit',d,'CRC16')
    # Recompute CRC after corrupting the first payload byte. Pin integrity
    # must fail on source comparison, before consulting the recorder.
    frame = bytearray(x&255 for x in d['records'][lane])
    frame[3] ^= 128
    n = 4 + (frame[0]&31)
    crc = crc_hqx(frame[:n],0xffff).to_bytes(2,'little')
    for j,v in enumerate(crc):
        for bit in range(8):
            edges[(n+j)*8+bit][1] = (v>>(7-bit))&1
    reject('valid CRC wrong source',d,'payload')
    return rejected


if __name__=='__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('folders',nargs='+',type=Path)
    for path in parser.parse_args().folders:
        names = check(path)
        print(path.name,'PASS; rejected',len(names),'mutations:',', '.join(names))
