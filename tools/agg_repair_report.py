"""Score matched early physical experiments; never classify these as signoff.

python3 tools/agg_repair_report.py BUILD RESET_DIR BROAD_DIR EARLY_DIR DATA_DIR
RESET_DIR and BROAD_DIR are the scratch roots printed by agg_channel_probe.py;
EARLY_DIR and DATA_DIR contain the corresponding agg_early_route.sh logs.
"""
import argparse
import hashlib
import json
from pathlib import Path
import re

from agg_buffer_audit import audit


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def one(path, pattern, cast=float):
    value, = re.findall(pattern, path.read_text(), re.M)
    return cast(value)


def early(path, capacity):
    log = path.read_text()
    for required in ('Global adjustment: 12%', 'Min routing layer: Metal2', 'Max routing layer: Metal4',
                     'Macros: 6', 'Timing is not available'):
        if required not in log:
            raise ValueError(f'unexpected screen setup: {path} missing {required}')
    totals = re.findall(r'^(Metal[234]|Total)\s+(\d+)\s+(\d+)\s+[\d.]+%\s+\d+\s+/\s+\d+\s+/\s+(\d+)', log, re.M)
    if len(totals)!=4 or totals[-1][:2] != ('Total',str(capacity)):
        raise ValueError(f'unexpected global-routing capacity in {path}')
    overflow = {layer:int(value) for layer,_,_,value in totals}
    if sum(overflow[m] for m in ('Metal2','Metal3','Metal4')) != overflow['Total']:
        raise ValueError('inconsistent congestion report')
    return dict(wire_um=one(path,r'Total wirelength: (\d+) um',int),overflow=overflow, capacity=capacity,
                demand=int(totals[-1][2]))


def report(design, control, broad, routes, separate, spread=None):
    reference, = (design/'runs/wokwi').glob('33-project-repairresetpostgpl')
    lef, = (design.parent/'pdk/ihp-sg13cmos5l/libs.ref/sg13cmos5l_stdcell/lef').glob('*stdcell.lef')
    areas = {name:float(w)*float(h) for name,w,h in re.findall(
        r'^MACRO (sg13cmos5l_buf_\d+)\s.*?SIZE ([.\d]+) BY ([.\d]+)',lef.read_text(),re.M|re.S)}
    measurements = {}
    trials = [(mode, (broad if mode in ('resetdecode','resetwide') else control)/mode,
               separate if mode=='resetdata' else routes, 717853)
              for mode in ('reset','resetdata','resetbus','resetdecode','resetwide')]
    if spread:
        for mode in ('resetbus','resetwide'):
            trials.append(('wide6-'+mode,spread/mode,routes.parent/'wider-repair/early',718133))
    for mode,folder,route,capacity in trials:
        probe = folder/'probe.log'
        graph = audit(reference,folder)
        if mode == 'reset' and len(set(graph['def_sha256']))!=1:
            raise ValueError('baseline placement replay differs from production')
        if graph['same_family_resizes']:
            raise ValueError(f'{mode}: unexpected non-buffer resizing')
        counts = graph['buffers_after']
        odb, = folder.glob('*.odb')
        manifest = (route/'inputs.sha256').read_text().splitlines()
        if f'{sha(odb)}  {odb}' not in manifest:
            raise ValueError(f'{mode}: different global-route input')
        measurements[mode] = dict(
            removed_before_repair=one(probe,r'Removed (\d+) buffers\.',int),
            buffer_count=sum(counts.values()),buffers_by_master=counts,
            buffer_area_um2=round(sum(areas[k]*v for k,v in counts.items()),4),
            contracted_signal_nets=graph['contracted_signal_nets'],
            nonbuffer_logic=graph['nonbuffer_instances'],def_sha256=graph['def_sha256'][1],
            placement_hpwl_um=one(probe,r'HPWL after\s+([0-9.]+) u'),
            early_setup_ns=one(probe,r'^worst slack max ([-0-9.]+)'),
            early_hold_ns=one(probe,r'^worst slack min ([-0-9.]+)'),
            early_electrical_flags=(folder/'electrical.rpt').read_text().count('(VIOLATED)'),
            spans_at_740=graph['origin_span_proxy'][1]['all']['cross_740um'],
            three_iteration_route=early(route/(folder.name+'.log'),capacity))
    mapped, = (design/'runs/wokwi').glob('06-yosys-synthesis/*.nl.v')
    if spread:
        alternative, = (design.parent/'agg14-wide6/runs/wokwi').glob('06-yosys-synthesis/*.nl.v')
        if sha(alternative) != sha(mapped):
            raise ValueError('different synthesized logic for the wider floorplan')
    return dict(scope='Same synthesis. Same placement except wide6 (two middle SRAMs moved horizontally by 89.92 um each). Step 33 pre-CTS STA and three-iteration global routes without timing prioritization. No extracted or detailed route claims.',
                design=design.name, synthesis_sha256=sha(mapped), variants=measurements)


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    for field in ('design','control','broad','routes','separate'):
        parser.add_argument(field,type=Path)
    parser.add_argument('--spread',type=Path,help='optional wide6 replay root; expects wider-repair/early next to EARLY_DIR')
    opts=parser.parse_args()
    print(json.dumps(report(**{k:v.resolve() if v else None for k,v in vars(opts).items()}),indent=2))
