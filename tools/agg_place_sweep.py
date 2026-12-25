"""Replay only LibreLane global placement with a read-only frozen ODB.

Run from WSL: python3 tools/agg_place_sweep.py ~/jane-street-asic/agg14a NEW_DIR baseline wire20 wire30 cap20
A placement screen, not routing or timing evidence. All original files remain
read-only in the container. Never substitute a replay ODB into a signoff run.
"""
import argparse
from collections import Counter
import hashlib
import json
from pathlib import Path
import re
import subprocess

from agg_routing import read_layout


TRIALS = {
    'baseline': ('0.25', ''),
    'wire15': ('0.15', ''), 'wire20': ('0.20', ''), 'wire30': ('0.30', ''),
    'wire35': ('0.35', ''), 'wire40': ('0.40', ''),
    'cap20': ('0.25', '-routability_max_inflation_total 0.20'),
    'cap16': ('0.25', '-routability_max_inflation_total 0.16'),
    'grt': ('0.25', '-routability_use_grt'),
    'bins': ('0.25', '-bin_grid_count 128'),
    'fanout': ('0.25', '-initial_place_max_fanout 6'),
    'skip': ('0.25', '-skip_initial_place'),
}


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def cuts(step):
    # Approximate horizontal track demand; ignores pad coordinates and counts
    # a branched net only once at any vertical cut. Not a congestion metric.
    srams, _, _, _, _, _, clocks, endpoints = read_layout(step)
    delta = Counter()
    for name, points in endpoints.items():
        if name in clocks or len(points)<2:
            continue
        x = [p[0] for p in points]
        delta[min(x)//10000+1] += 1
        delta[max(x)//10000+1] -= 1
    profile = []
    total = 0
    for k in range(1,173):
        total += delta[k]
        profile.append(total)
    obstructed = [value if any(x < k*10000 < x+236800 for x,_ in srams.values()) else 0
                  for k,value in enumerate(profile,1)]
    return dict(max_spans=max(profile), max_over_sram=max(obstructed),
                worst_x_um=(obstructed.index(max(obstructed))+1)*10,
                at_740=profile[73], at_980=profile[97], spans_10um=profile)


def replay(design, dest, trial, threads):
    root = Path(__file__).resolve().parents[1]
    pdk = design.parent/'pdk'
    flow = design/'runs/wokwi'
    step, = flow.glob('29-openroad-globalplacement')
    source, = flow.glob('28-odb-applydeftemplate/*.odb')
    netlist, = flow.glob('06-yosys-synthesis/*.nl.v')
    args = (step/'COMMANDS').read_text().replace(str(step),str(dest)).split()
    if args[0]!='openroad' or not args[-1].endswith('/openroad/gpl.tcl'):
        raise ValueError('unexpected global placement script')
    scripts = Path(args[-1]).parent.parent
    args[args.index('-threads')+1]=str(threads)
    image = re.search(r'export image=(\S+)',(root/'tools/ihp.sh').read_text())[1]
    coef, flags = TRIALS[trial]
    env = (step/'_env.tcl').read_text().replace(str(step),str(dest))
    if str(source) not in env or env.count('set ::env(PL_WIRE_LENGTH_COEF) 0.25\n') != 1:
        raise ValueError('unexpected input or placement baseline')
    env = env.replace('set ::env(PL_WIRE_LENGTH_COEF) 0.25\n', f'set ::env(PL_WIRE_LENGTH_COEF) {coef}\n')
    libs = re.findall(r'^\+ read_liberty -corner (\S+) (\S+)', (step/'openroad-globalplacement.log').read_text(), re.M)
    if len(libs)!=2 or any(corner!='nom_typ_1p20V_25C' for corner,_ in libs):
        raise ValueError('missing placement libraries')
    env += '\nset ::env(_LIB_CORNER_0) "nom_typ_1p20V_25C ' + ' '.join(path for _,path in libs) + '"\n'
    excl = (pdk/'ihp-sg13cmos5l/libs.tech/librelane/sg13cmos5l_stdcell/pnr_exclude.cells').read_text().split()
    env += 'set ::env(_PNR_EXCLUDED_CELLS) {' + ' '.join(excl) + '}\nset ::env(_SDC_IN) $::env(FALLBACK_SDC)\n'
    dest.mkdir()
    (dest/'_env.tcl').write_text(env)
    if flags:
        hook = ('rename global_placement agg_original_gpl\nproc global_placement {args} {\n'
                f'    return [agg_original_gpl {{*}}$args {flags}]\n}}\nsource {args[-1]}\n')
        (dest/'gpl.tcl').write_text(hook)
        args[-1] = str(dest/'gpl.tcl')
    command = ['podman','run','--rm','--network=none','--memory=850m','--cpu-shares=128',
               '-v',f'{design}:{design}:ro','-v',f'{pdk}:{pdk}:ro','-v',f'{dest}:{dest}',
               '-w',str(dest),'-e',f'SCRIPTS_DIR={scripts}','-e',f'STEP_DIR={dest}',
               '-e',f'_TCL_ENV_IN={dest}/_env.tcl','-e','PDK=ihp-sg13cmos5l','-e',f'PDK_ROOT={pdk}',image,*args]
    log = dest/'placement.log'
    with log.open('w') as out:
        subprocess.run(command,stdout=out,stderr=subprocess.STDOUT,check=True)
    text = log.read_text()
    metric = lambda name: float(re.search(re.escape(name)+r'\s*([0-9.]+)',text)[1])
    stats = dict(trial=trial,coef=coef,extra=flags,threads=threads,
                 source_odb_sha256=sha(source),mapped_sha256=sha(netlist),
                 hpwl_um=metric('Final HPWL (um):'),
                 congestion_estimate=metric('Routability final weighted congestion:'),
                 effective_density=metric('Target density at minimum routing congestion:'),
                 **cuts(dest))
    (dest/'metrics.json').write_text(json.dumps(stats,indent=2)+'\n')
    print({k:v for k,v in stats.items() if k!='spans_10um' and not k.endswith('sha256')}, flush=True)


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('design',type=Path)
    p.add_argument('out',type=Path)
    p.add_argument('trials',nargs='+',choices=TRIALS)
    p.add_argument('--threads',type=int,choices=range(1,21),default=4)
    a=p.parse_args()
    a.out.mkdir(parents=True,exist_ok=False)
    for trial in a.trials:
        replay(a.design.resolve(),a.out.resolve()/trial,trial,a.threads)
