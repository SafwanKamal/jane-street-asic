"""Verify physical locality and pin equivalence before and after ECO rerouting."""
from collections import Counter
from hashlib import sha256
import argparse
import json
from pathlib import Path
import re
from compare import sections, require, BRANCHES


def scan(path):
    raw=path.read_bytes(); text=raw.decode()
    cells=sections(text,'COMPONENTS'); nets=sections(text,'NETS')
    pins={}; wires={}
    for key,row in nets.items():
        endpoints,sep,rest=row.partition(' + ')
        pins[key]=Counter(a+'/'+b for a,b in re.findall(r'\( (\S+) (\S+) \)',endpoints))
        require(sep and pins[key] and max(pins[key].values())==1,'incomplete net '+key)
        wires[key]=rest.strip()
    return cells,pins,wires,sha256(raw).hexdigest()


def audit(base,build,routed):
    control=base/'agg17-stop1-route'; eco=base/build
    path,=(control/'runs/wokwi').glob('47-*/*.def')
    plan=json.loads((eco/'local/plan.json').read_bytes())
    src,expected,old,orig=scan(path)
    require(plan['def_sha256']==orig and plan['control']==control.name,'wrong control')
    new=eco/'local/local.def'
    if routed:new,=(eco/'runs/wokwi').glob('*-openroad-detailedrouting/*.def')
    cells,pins,wires,after=scan(new)
    # Independently require the same logical splits as the first ECO, not a
    # possibly changed or incomplete list of candidates from route_plan.py.
    wanted={n:(d,sorted(m.split())) for n,d,m in BRANCHES.values()}
    require(len(plan['changes'])==len(wanted) and {b['net']:(b['driver'],sorted(b['move'])) for b in plan['changes']}==wanted,'unexpected branch set')
    touched=set(); added=set()
    for b in plan['changes']:
        name='agg17_'+b['name'];key=b['net'];other=name+'_out';moved=Counter(b['move'])
        require(name not in src and other not in expected and moved<=expected[key],'invalid split '+key)
        x,y,o=b['site']
        require(cells[name].strip()==f'sg13cmos5l_buf_8 + PLACED ( {x} {y} ) {o}','buffer moved: '+name)
        expected[key]=expected[key]-moved+Counter([name+'/A'])
        expected[other]=moved+Counter([name+'/X'])
        touched.update((key,other));added.add(name)
    require(set(src)<=set(cells),'lost cells')
    extra=set(cells)-set(src)-added
    require(not extra or routed and all(cells[k].startswith('sg13cmos5l_antennanp ') for k in extra),'unexpected additional cells')
    for pin in extra:
        found=[k for k in pins if pin+'/A' in pins[k]]
        require(len(found)==1,'antenna terminal count')
        expected[found[0]][pin+'/A']+=1
    require(expected==pins,'signal connectivity mismatch')
    moved_cells=[k for k in src if cells[k]!=src[k]]
    require(not moved_cells,'existing placements changed: '+str(moved_cells[:5]))
    rerouted=sorted(k for k in old if k not in touched and wires[k]!=old[k])
    require(routed or not rerouted,'unrelated wires disturbed before DRT')
    if routed:
        require(all('+ ROUTED' in wires[k] for k in touched),'unrouted branch')
    return dict(scope='Post-DRT' if routed else 'Incremental routing input',control_def_sha256=orig,def_sha256=after,
                unchanged_original_cells=len(src),added_buffers=len(added),added_antenna_cells=len(extra),
                endpoints_match=True,signal_nets=len(pins),unrelated_nets=len(old)-len(wanted),
                unrelated_route_text_changes=len(rerouted),rerouted_examples=rerouted[:12])


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('base',type=Path);p.add_argument('build');p.add_argument('--routed',action='store_true')
    print(json.dumps(audit(**vars(p.parse_args())),indent=2))
