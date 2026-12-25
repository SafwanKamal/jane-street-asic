"""Compare two pre-route DEF signal graphs after contracting ordinary A->X buffers.

Only for matched stages of this project. Does not prove slew, timing, power,
placement legality or physical signoff. Check all of those on the actual build.
"""
import argparse
from collections import Counter, defaultdict
import hashlib
import json
from pathlib import Path
import re

if __package__:
    from .agg_routing import read_layout, net_tracer
else:
    from agg_routing import read_layout, net_tracer


BUFFER = re.compile(r'sg13cmos5l_buf_(?:1|2|4|8|16)')


def section(text, label):
    match = re.search(rf'^{label} (\d+) ;\n(.*?)^END {label}$', text, re.M | re.S)
    if not match:
        raise ValueError(f'missing {label}')
    entries = re.findall(r'^    - (\S+) (.*?);', match[2], re.M | re.S)
    if len(entries) != int(match[1]) or len(dict(entries)) != len(entries):
        raise ValueError(f'bad {label} count')
    return dict(entries)


def topology(text):
    parts = {key:value.split()[0] for key,value in section(text, 'COMPONENTS').items()}
    buffers = {name for name,kind in parts.items() if BUFFER.fullmatch(kind)}
    # OpenROAD regenerates the numeric suffix of each tie after buffer
    # insertion. Keep polarity, count and the exact full sink list, not
    # the generated tie instance name. Never merge separate tie groups.
    ties = {name for name,kind in parts.items() if kind in ('sg13cmos5l_tiehi','sg13cmos5l_tielo')}
    regular = {key:value for key,value in parts.items() if key not in buffers and key not in ties}
    directions = {name:re.search(r'\+ DIRECTION (\w+)',body)[1]
                  for name,body in section(text, 'PINS').items()}
    connections = {}
    for net,body in section(text, 'NETS').items():
        if not re.search(r'\+ USE (SIGNAL|CLOCK)\s*$', body):
            raise ValueError(f'not a pre-route signal net: {net}')
        terms = re.findall(r'\( (\S+) (\S+) \)', body)
        if not terms or body.count('(') != len(terms):
            raise ValueError(f'unparsed connection on {net}')
        drivers = 0
        for term in terms:
            inst,pin = term
            # Single-driver signal nets in this library only. This also
            # rejects a reversed A/X pair, even if the partition is identical.
            if inst == 'PIN':
                drivers += directions[pin] == 'INPUT'
            else:
                drivers += pin in ('X','Y','Q','L_HI','L_LO') or pin.startswith('A_DOUT[')
            if term in connections or (inst not in parts and inst != 'PIN'):
                raise ValueError(f'invalid endpoint {term}')
            if inst in buffers and pin not in ('A','X'):
                raise ValueError(f'unexpected buffer pin {term}')
            connections[term] = net
        if drivers != 1:
            raise ValueError(f'expected one driver for {net}, got {drivers}')
    parent = {}
    for name in buffers:
        a, x = connections[name,'A'], connections[name,'X']
        if x in parent:
            raise ValueError(f'multiple buffer outputs on {x}')
        parent[x] = a
    def source(net):
        seen = set()
        while net in parent:
            if net in seen:
                raise ValueError('buffer loop')
            seen.add(net)
            net = parent[net]
        return net
    for net in parent:
        source(net)
    groups = defaultdict(list)
    for pin,net in connections.items():
        if pin[0] not in buffers:
            groups[source(net)].append(pin)
    normalized = sorted(tuple(sorted((('@'+parts[inst] if inst in ties else inst),pin)
                                     for inst,pin in pins)) for pins in groups.values())
    if sum(inst in ties for inst,pin in connections) != len(ties):
        raise ValueError('unexpected disconnected or multi-pin tie')
    return regular, normalized, Counter(parts[i] for i in buffers)


def compare(first, second):
    a, nets, before = topology(first)
    b, other, after = topology(second)
    if a.keys() != b.keys():
        raise ValueError(f'non-buffer instance set changed: {sorted(a.keys() ^ b.keys())[:4]}')
    resized = []
    for name,old in a.items():
        new = b[name]
        if old == new:
            continue
        if not old.startswith('sg13cmos5l_') or re.sub(r'_\d+$','',old) != re.sub(r'_\d+$','',new):
            raise ValueError(f'cell function changed on {name}: {old} -> {new}')
        resized.append(name)
    if nets != other:
        raise ValueError('non-buffer connectivity changed')
    return dict(nonbuffer_instances=len(a), contracted_signal_nets=len(nets),
                same_family_resizes=len(resized), buffers_before=before, buffers_after=after)


def metrics(folder):
    _,_,cells,_,drivers,inputs,clocks,points = read_layout(folder)
    _, family, _ = net_tracer(cells, drivers, inputs, clocks)
    groups = defaultdict(Counter)
    for net, coords in points.items():
        if len(coords)<2 or net in clocks:
            continue
        xs,ys=zip(*coords)
        for key in {family(net),'all'}:
            g = groups[key]
            g['hpwl_dbu'] += max(xs)-min(xs)+max(ys)-min(ys)
            g['cross_740um'] += int(min(xs)<740000<=max(xs))
            g['buffer_nets'] += int(cells.get(drivers.get(net),'').startswith('buf_'))
    return {key:groups[key] for key in ('all','io:rst_n','bus_wdata','a','bus_valid')}


def audit(reference, variant):
    files = []
    for folder in (reference,variant):
        path, = folder.glob('*.def')
        files.append(path)
    result = compare(*(f.read_text() for f in files))
    result['def_sha256'] = [hashlib.sha256(f.read_bytes()).hexdigest() for f in files]
    result['origin_span_proxy'] = [metrics(p) for p in (reference,variant)]
    return result


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('reference',type=Path)
    parser.add_argument('variant',type=Path)
    args=parser.parse_args()
    print(json.dumps(audit(args.reference,args.variant),indent=2,sort_keys=True))
