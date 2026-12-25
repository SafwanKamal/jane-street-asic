"""Diagnose fixed SRAM channels, mapped nets and global overflow from an IHP snapshot.

Example: python3 tools/agg_routing.py ~/jane-street-asic/agg5 --grid agg5.tsv
Use agg_congestion.tcl to export the chosen step's ODB. No design files are changed.
The grid sum uses positive local overflow only; it can differ slightly from the
router's edge accounting. Guide crossings are not detailed wire geometries.
"""
import argparse
from collections import Counter, defaultdict
from functools import lru_cache
import json
from pathlib import Path
import re
from statistics import median


PITCH = 7200  # DBU, for this floorplan only
CUT = 864000  # boundary between adjacent global cells near die center


def middle(x):
    return 700000 <= x < 1000000


def footprint(x, y, srams, margin=0):
    return any(a-margin <= x <= a+236800+margin and b-margin <= y <= b+118780+margin
               for a, b in srams.values())


def read_layout(step):
    path, = step.glob('*.def')
    text = path.read_text().replace('\\', '')
    if not all(token in text for token in ['UNITS DISTANCE MICRONS 1000 ;',
            'DIEAREA ( 0 0 ) ( 1724160 710640 ) ;']):
        raise ValueError('unexpected layout grid or units')
    kinds, loc, srams = {}, {}, {}
    for name, kind, x, y in re.findall(r'^    - (\S+) (\S+) .*?\+ (?:PLACED|FIXED) \( (\d+) (\d+) \)', text, re.M):
        loc[name] = int(x), int(y)
        kinds[name] = kind.removeprefix('sg13cmos5l_')
        if kind.startswith('RM_IHPSG13_1P_256x16'):
            srams[name] = loc[name]
    if len(srams) != 6:
        raise ValueError('expected six 256x16 SRAMs')
    stripes = [(int(x), int(w)) for w, x in re.findall(r'Metal4 (\d+) \+ SHAPE STRIPE \( (\d+) \d+ \) \( \d+ \d+ \)', text)]
    net_text = text.split('\nNETS ')[1].split('END NETS')[0]
    drivers, inputs, registers, clocks = {}, defaultdict(list), {}, set()
    endpoints = {}
    for name, body in re.findall(r'^    - (\S+) (.*?);', net_text, re.M | re.S):
        if '+ USE CLOCK' in body:
            clocks.add(name)
        points = []
        endpoints[name] = points
        for inst, pin in re.findall(r'\( (\S+) (\S+) \)', body):
            if inst == 'PIN':
                continue
            points.append(loc[inst])
            if pin in ('Q', 'X', 'Y', 'L_LO', 'L_HI') or pin.startswith('A_DOUT'):
                drivers[name] = inst
                if pin == 'Q':
                    registers[name] = loc[inst]
            elif pin not in ('CLK', 'RESET_B', 'VSS', 'VDD'):
                inputs[inst].append(name)
    return srams, stripes, kinds, registers, drivers, inputs, clocks, endpoints


def stripe_stats(stripes):
    # Project vertical rails onto X, not a routable-track or via capacity.
    result = {}
    for lo, hi in ((0, 1724160), (397520, 745200), (745200, 982000), (982000, 1318440)):
        covered = sum(max(0, min(hi, x + w/2) - max(lo, x - w/2)) for x, w in stripes)
        result[f'{lo}:{hi}'] = round(100*covered/(hi-lo), 2)
    return result


def net_tracer(kinds, drivers, inputs, clocks):
    # Trace exactly through buffers/inverters/delay cells. Stop at the first
    # logic gate; multi-input nets are not assigned to a guessed RTL block.
    @lru_cache(None)
    def root(net):
        inst = drivers.get(net)
        if net in clocks or not inst:
            return net
        if kinds[inst].startswith(('buf_', 'inv_', 'dlygate')) and len(inputs[inst]) == 1:
            return root(inputs[inst][0])
        return net

    @lru_cache(None)
    def family(net):
        src = root(net)
        if src in clocks:
            return 'clock'
        if src not in drivers:
            return 'io:' + src.split('[')[0]
        if re.fullmatch(r'(_\d+_|net\d*)', src):
            return 'anonymous logic'
        return re.sub(r'\[\d+\]', '', src)

    @lru_cache(None)
    def cone(net):
        # All register/PI/macro ancestors without crossing a storage element.
        # Each net can carry dependencies from several groups at once.
        inst = drivers.get(net)
        if not inst or net in clocks or kinds[inst].startswith(('df', 'RM_')):
            return frozenset([family(net)])
        return frozenset().union(*(cone(n) for n in inputs[inst]))
    return root, family, cone


def span_stats(endpoints, family, root):
    # Cell-origin proxy only, including buffer hops. Ignore package pins and
    # power/clock nets; compare like-for-like placements, not routed length.
    spans = Counter()
    across = Counter()
    logical = set()
    for net, points in endpoints.items():
        if len(points) < 2 or net in ('VGND', 'VPWR') or family(net) == 'clock':
            continue
        xs, ys = zip(*points)
        spans[family(net)] += max(xs)-min(xs)+max(ys)-min(ys)
        if min(xs) < CUT <= max(xs):
            across[family(net)] += 1
            logical.add(root(net))
    return dict(total_origin_hpwl_um=round(sum(spans.values())/1000,1),
                center_spans=sum(across.values()), distinct_roots=len(logical),
                reset_spans=across['io:rst_n'], reset_origin_hpwl_um=round(spans['io:rst_n']/1000,1),
                families=across.most_common(12))


def dependencies(nets, cone):
    counts = Counter()
    for n in nets:
        upstream = cone(n)
        for group, names in [('queue_head', ('port.head',)), ('host_bus', ('bus_wdata','a','bus_valid')),
                             ('scheduler_state', ('sched.', 'o_flow')), ('reset', ('io:rst_n',)),
                             ('sram_dout', ('port.store.dout',))]:
            if any((s.startswith(name) if name.endswith('.') else s == name)
                   for name in names for s in upstream):
                counts[group] += 1
    return counts


def grid_stats(path, srams):
    totals, band, inside, nearby = (Counter() for _ in range(4))
    strips, blocks, cuts = Counter(), Counter(), Counter()
    rows = path.read_text().splitlines()[1:]
    if len(rows) != 239*98*3:
        raise ValueError('expected 239 x 98 grid on three layers')
    for row in rows:
        metal, x, y, capacity, usage = row.split()
        x, y = int(x), int(y)
        overflow = int(float(usage) - float(capacity))
        if overflow <= 0:
            continue
        totals[metal] += overflow
        if middle(x):
            band[metal] += overflow
        if footprint(x+3600, y+3600, srams):
            inside[metal] += overflow
        if footprint(x+3600, y+3600, srams, 20000):
            nearby[metal] += overflow
        strips[x//50000*50] += overflow
        blocks[x//100000*100, y//100000*100] += overflow
        if metal == 'Metal3':
            cuts[x] += overflow
    return dict(positive_overflow=totals, central_band=band,
                central_percent=round(100*sum(band.values())/max(1, sum(totals.values())), 2),
                in_macro_xy=inside, within_macro_or_20um=nearby,
                by_x_50um=dict(sorted(strips.items())), hot_100um_bins=blocks.most_common(8),
                worst_m3_columns_dbu=cuts.most_common(5))


def guide_stats(step, family, root, srams, cone):
    crossing, vertical, lengths, cut_counts = set(), set(), Counter(), Counter()
    # Count unique nets with guide spanning both cells beside x=864 um.
    with (step/'after_grt.guide').open() as f:
        for line in f:
            line = line.strip()
            if line in ('(', ')', ''):
                continue
            if ' ' not in line:
                net = line.replace('\\', '')
                continue
            a, b, c, d, layer = line.split()
            x, y, x1, y1 = map(int, (a, b, c, d))
            if layer == 'Metal3' and x < CUT < x1:
                crossing.add(net)
            if layer == 'Metal4' and y1-y > PITCH and any(
                    a <= (x+x1)//2 < a+236800 and y < b+118780 and y1 > b
                    for a, b in srams.values()):
                vertical.add(net)
            if layer == 'Metal3':
                for edge in range(x+PITCH, x1, PITCH):
                    cut_counts[edge] += 1
                lengths[family(net)] += max(0, x1-x-PITCH)
    def summarize(nets):
        counts = Counter(family(net) for net in nets)
        return dict(nets=len(nets), distinct_drivers=len({root(net) for net in nets}),
                    upstream_dependencies=dependencies(nets, cone),
                    families=counts.most_common(20), scheduler_named=sum(v for k,v in counts.items() if k.startswith('sched.')),
                    head_data=counts['port.head'], sram_data=counts['port.store.dout'])
    return dict(m3_center=summarize(crossing), m4_over_macros=summarize(vertical),
                m3_guide_spans_at_x_um={x:cut_counts[x*1000] for x in (288,576,720,792,864,936,1008,1152,1440)},
                longest_m3_families_um=[(key, round(value/1000,1)) for key,value in lengths.most_common(16)])


def drc_stats(path, srams, family, root, drivers, cone):
    text = path.read_text()
    markers = re.findall(r'violation type: (.*?)\n\s*srcs: (.*?)\n\s*bbox = \(([\d.]+), ([\d.]+)\) - \(([\d.]+), ([\d.]+)\) on Layer (\w+)', text)
    if len(markers) != text.count('violation type:'):
        raise ValueError('unparsed marker')
    counts, layers, nets, families, bins = (Counter() for _ in range(5))
    for kind, src, x, y, x1, y1, layer in markers:
        x, y = (float(x)+float(x1))*500, (float(y)+float(y1))*500
        names = set(re.findall(r'net:(\S+)', src.replace('\\', '')))
        power = bool(names & {'VPWR', 'VGND'})
        inst = 'store.macro' in src
        names -= {'VPWR', 'VGND'}
        nets.update(names)
        families.update({family(n) for n in names})
        counts['central_band'] += middle(x)
        counts['power_named'] += power
        counts['sram_named'] += inst
        counts['power_or_sram_named'] += power or inst
        counts['inside_sram_xy'] += footprint(x,y,srams)
        counts['within_sram_or_20um'] += footprint(x,y,srams,20000)
        counts['short'] += kind == 'Short'
        layers[layer] += 1
        bins[int(x//20000)*20,int(y//20000)*20] += 1
    return dict(snapshot=str(path.name), count=len(markers), categories=counts,
                by_layer=layers, hot_20um_bins=bins.most_common(8), signal_nets=len(nets),
                unmapped_nets=sum(n not in drivers for n in nets),
                upstream_dependencies=dependencies(nets, cone),
                named_family_marker_counts=families.most_common(20),
                most_frequent_signals=[(n, root(n), count) for n,count in nets.most_common(12)])


def study(build, step_num, grid, drc):
    step, = (build/'runs/wokwi').glob(f'{step_num:02d}-*')
    srams, stripes, kinds, registers, drivers, inputs, clocks, endpoints = read_layout(step)
    root, family, cone = net_tracer(kinds, drivers, inputs, clocks)
    coords = defaultdict(list)
    for name, xy in registers.items():
        group = name.split('.')[0] if '.' in name else 'top'
        coords[group].append(xy)
    summary = dict(run=build.name, step=step.name, sram_origins_dbu=srams,
                   m4_stripes_by_width_dbu=Counter(w for x,w in stripes),
                   m4_rail_width_pct_by_x_dbu=stripe_stats(stripes),
                   register_groups={group:dict(bits=len(pts), median_xy_um=[median(v)/1000 for v in zip(*pts)])
                                    for group,pts in coords.items()},
                   spans=span_stats(endpoints, family, root),
                   grid=grid_stats(grid, srams), guides=guide_stats(step, family, root, srams, cone))
    if drc:
        summary['drc'] = drc_stats(drc, srams, family, root, drivers, cone)
    return summary


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('build', type=Path)
    parser.add_argument('--step', type=int, default=45)
    parser.add_argument('--grid', type=Path, required=True)
    parser.add_argument('--drc', type=Path)
    args = parser.parse_args()
    print(json.dumps(study(args.build, args.step, args.grid, args.drc), indent=2))
