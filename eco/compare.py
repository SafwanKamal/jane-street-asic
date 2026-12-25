"""Check the post-GRT logical DEF diff, independently of the ECO Tcl log."""
import argparse
from collections import Counter
from hashlib import sha256
import json
from pathlib import Path
import re

# Old net, old driver, and the only permitted load moves.
BRANCHES = {
    'slew0': ('_22150_', '_48625_/Y', '_53568_/A _48626_/A'),
    'slew1': ('_11473_', '_35085_/Y', 'ANTENNA_8/A _35088_/A2'),
    'cap0': ('net11469', 'wire11470/X', 'wire145/A'),
    'cap1': ('net11752', 'wire11753/X', '_41171_/A _41163_/A1 _40972_/A'),
    'fan': ('net288', 'fanout288/X', 'ANTENNA_19/A ANTENNA_18/A _39662_/A1 _35127_/A1'),
}


def require(ok, why):
    if not ok:
        raise ValueError(why)


def sections(text, name):
    body = text.split('\n'+name+' ', 1)[1].split('\nEND '+name, 1)[0]
    size,body=body.split(';',1)
    rows=re.findall(r'^    - (\S+) (.*?);',body,re.M|re.S)
    require(int(size)==len(rows)==len(dict(rows)), 'incomplete '+name)
    return dict(rows)


def snapshot(build):
    folder,=(build/'runs/wokwi').glob('*-project-aggdrivepostgrt')
    path,=folder.glob('*.def')
    raw=path.read_bytes(); text=raw.decode()
    parts=sections(text,'COMPONENTS')
    cells={k:v.split()[0] for k,v in parts.items()}
    macros={k:v for k,v in parts.items() if 'store.macro' in k and v.startswith('RM_IHP')}
    pins={}
    for net,row in sections(text,'NETS').items():
        terms=re.findall(r'\( (\S+) (\S+) \)',row.split(' + ',1)[0])
        require(terms and len(terms)==len(set(terms)), 'missing or duplicate pins on '+net)
        pins[net]=Counter(a+'/'+b for a,b in terms)
    return cells,macros,pins,sha256(raw).hexdigest(),(folder/'drive_changes.txt').read_bytes()


def compare(before,after):
    cells,macros,nets,old,drive=snapshot(before)
    actual,placed,observed,new,repeat=snapshot(after)
    require(drive==repeat,'stock drive pass changed')
    require(len(macros)==6 and placed==macros,'SRAMs changed')
    for branch,(net,driver,moved) in BRANCHES.items():
        tag='agg17_'+branch
        require(tag not in cells and tag+'_out' not in nets and driver in nets[net],'wrong baseline')
        cells[tag]='sg13cmos5l_buf_8'
        sinks=Counter(moved.split())
        require(sinks<=nets[net] and driver not in sinks,'missing sink')
        nets[net]=nets[net]-sinks+Counter([tag+'/A'])
        nets[tag+'_out']=sinks+Counter([tag+'/X'])
    require(cells==actual,'unexpected cell changes')
    require(nets==observed,'unexpected signal connectivity changes')
    return dict(scope='Post-global-route structural comparison of cells and NETS pins. Not extracted STA, routed gates, power verification, DRC or LVS.',
                original_def_sha256=old,eco_def_sha256=new,drive_sha256=sha256(drive).hexdigest(),
                cells=len(cells),signal_nets=len(nets),unchanged_sram_placements=len(macros),branches=BRANCHES)


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('before',type=Path);p.add_argument('after',type=Path)
    print(json.dumps(compare(**vars(p.parse_args())),indent=2))
