"""Compare extracted physical screens, not a combined signoff result."""
import argparse
import json
from pathlib import Path
from route_plan import digest, failures
from compare import require, sections
import re

CORNERS=('nom_fast_1p32V_m40C','nom_typ_1p20V_25C','nom_slow_1p08V_125C')


def wire_caps(path):
    names={};caps={};units=False
    with path.open() as stream:
        for line in stream:
            if line.startswith('*C_UNIT'):
                units=line.split()==['*C_UNIT','1','PF']
            elif line.startswith('*D_NET '):
                _,key,value=line.split()
                caps[names[key]]=float(value)
            elif not caps and line.startswith('*') and line[1].isdigit():
                key,name=line.split()
                names[key]=name
    require(units and len(caps)>40000,'missing routed SPEF or non-pF units')
    return caps


def extract(chip):
    run=chip/'runs/wokwi'
    resolved=json.loads((run/'resolved.json').read_bytes())
    require(resolved['CLOCK_PERIOD']==20 and resolved['MAX_FANOUT_CONSTRAINT']==8 and
            resolved['PDK']=='ihp-sg13cmos5l' and resolved['DESIGN_NAME']=='tt_um_safwankamal_agg','wrong timing setup')
    sta,=run.glob('*-openroad-stapostpnr')
    state=sta/'state_out.json';m=json.loads(state.read_bytes())['metrics']
    require(m['design__instance__count__macros']==6,'SRAM count')
    for corner in CORNERS:
        require((sta/corner/'checks.rpt').is_file(),'missing '+corner)
    reports={key:digest(sta/key/'checks.rpt') for key in CORNERS}
    spef,=run.glob('*-openroad-rcx/nom/*.spef')
    caps=wire_caps(spef)
    drt,=run.glob('*-openroad-detailedrouting/*.def')
    filled,=run.glob('*-openroad-fillinsertion/*.nl.v')
    netpins=sections(drt.read_text(),'NETS')
    issues=failures(run);mapped={};seen=set()
    for name,line in netpins.items():
        pins={a+'/'+b for a,b in re.findall(r'\( (\S+) (\S+) \)',line.split(' + ',1)[0])}
        bad=sorted(pins & issues.keys())
        if bad:
            seen.update(bad);mapped[name]={pin:sorted(issues[pin]) for pin in bad}
    require(seen==set(issues),'unmapped failure')
    counts={k:m['design__max_'+k+'_violation__count'] for k in ('slew','cap','fanout')}
    for kind,k in [('capacitance','cap'),('slew','slew'),('fanout','fanout')]:
        require(counts[k]==sum(kind in v for v in issues.values()),'unexpected corner union: '+k)
    screen={k:m[k] for k in ['route__drc_errors','antenna__violating__nets','antenna__violating__pins',
            'design__critical_disconnected_pin__count','route__wirelength','design__instance__utilization__stdcell',
            'timing__setup_vio__count','timing__hold_vio__count']}
    corners={c:{t+'_ns':m['timing__'+t+'__ws__corner:'+c] for t in ['setup','hold']} for c in CORNERS}
    return dict(sha256=dict(checks=reports,sta=digest(state),spef=digest(spef),routed_def=digest(drt),filled_netlist=digest(filled)),
                checks=screen,slack=corners,electrical_counts=counts,failing_nets=mapped),caps


def report(base,build):
    stages={};values={}
    for tag in ['agg17-stop1-route',build]:
        stages[tag],values[tag]=extract(base/tag)
    plan=json.loads((base/build/'local/plan.json').read_bytes())
    splits={}
    for b in plan['changes']:
        net=b['net'];other='agg17_'+b['name']+'_out'
        splits[net]=dict(original_wire_pf=values[plan['control']][net],upstream_wire_pf=values[build][net],
                         downstream_wire_pf=values[build][other],target=b['kind'],site_dbu=b['site'])
    return dict(scope='STOP_RX, 50 MHz nominal-RC extracted STA at three PVT corners. SPEF wire capacitances exclude pin loads; use STA for limits. Not LVS, GDS DRC, SDF or silicon.',
                builds=stages,local_splits=splits)


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('base',type=Path);parser.add_argument('build')
    print(json.dumps(report(**vars(parser.parse_args())),indent=2))
