"""Measure Magic Cnt.c markers in the unchanged IHP SRAM against KLayout's rules.

Use the checks venv. The reference report must come from the standalone PDK
macro with the PDK's read_sram_gds.tcl patterns. This is a diagnostic, not a
DRC waiver: other rules or additional markers cause the comparison to fail.
"""
import argparse
from collections import Counter
from decimal import Decimal
from hashlib import file_digest
import json
from pathlib import Path
import re

import klayout.db as k

CELL = 'RM_IHPSG13_1P_256x16_c2_bm_bist'


def digest(path):
    with path.open('rb') as f:
        return file_digest(f, 'sha256').hexdigest()


def markers(path, top):
    lines = path.read_text().splitlines()
    if not lines or lines[0] != top:
        raise ValueError(f'Unexpected or incomplete Magic report: {path}')
    values, rule, count = [], None, None
    for line in lines[1:]:
        if not line or line.startswith('---'):
            continue
        if line.startswith('[INFO] COUNT:'):
            count = int(line.split()[-1])
        elif line.startswith('[INFO]'):
            continue
        elif line.startswith(' '):
            coords = [Decimal(s.removesuffix('um')) * 1000 for s in line.split()]
            if rule is None or len(coords) != 4 or any(c != int(c) for c in coords):
                raise ValueError(f'Unexpected marker: {line}')
            if coords[0] >= coords[2] or coords[1] >= coords[3]:
                raise ValueError(f'Degenerate marker: {line}')
            values.append((rule, k.Box(*map(int, coords))))
        elif re.search(r'\(Cnt\.c(?: SRAM exception)?\)$', line):
            rule = line
        else:
            raise ValueError(f'Unexpected Magic rule: {line}')
    if count != len(values):
        raise ValueError('Magic report count missing or inconsistent')
    return values


def polygons(cell, layer, datatype=0):
    return k.Region(cell.begin_shapes_rec(cell.layout().layer(layer, datatype))).merged()


def measure(cell, items, limits):
    active = polygons(cell, 1)
    contacts = polygons(cell, 6)
    digital, sram = polygons(cell, 16), polygons(cell, 25)
    stats = Counter()
    for rule, box in items:
        found = list(contacts.interacting(k.Region(box)).each())
        if len(found) != 1 or not (k.Region(box) - k.Region(found[0])).is_empty():
            raise ValueError(f'Not a unique contact marker: {box}')
        contact = k.Region(found[0])
        # The largest square expansion contained in Activ is a conservative
        # lower bound on the Euclidean enclosure tested by the KLayout deck.
        low, high = 0, 1000
        while high - low > 1:
            mid = (low + high) // 2
            if (contact.sized(mid) - active).is_empty():
                low = mid
            else:
                high = mid
        if (contact.sized(low) - sram).is_empty():
            key = 'Cnt_c_sram'
        elif (contact.sized(low) - digital).is_empty() and (contact.sized(low) & sram).is_empty():
            key = 'Cnt_c_digibnd'
        else:
            raise ValueError(f'Unexpected contact context at {box}')
        limit = round(limits[key] * 1000)
        if low < limit:
            raise ValueError(f'{key} failed: {low} nm < {limit} nm at {box}')
        stats[rule, key, limit, low] += 1
    return [dict(magic=rule, klayout=key, minimum_nm=limit, measured_nm=low, count=count)
            for (rule, key, limit, low), count in sorted(stats.items())]


def verify_splits(expected, got):
    """Prove each unmatched reference box is tiled, not just equal in area.

    After cancelling exact matches with multiplicity, every remaining piece
    must belong to a single parent of the same rule. The XOR proves coverage;
    the sum of individual areas detects overlaps and duplicate pieces.
    """
    parents = [(rule, k.Box.from_s(box), []) for rule, box in (expected - got).elements()]
    for rule, text in (got - expected).elements():
        piece = k.Box.from_s(text)
        owners = [parts for label, box, parts in parents if label == rule
                  and box.left <= piece.left and piece.right <= box.right
                  and box.bottom <= piece.bottom and piece.top <= box.top]
        if len(owners) != 1:
            raise ValueError(f'No unique same-rule parent for {rule} {piece}')
        owners[0].append(piece)
    histogram = Counter()
    for rule, box, pieces in parents:
        region = k.Region()
        for part in pieces:
            region.insert(part)
        if (len(pieces) < 2 or sum(p.area() for p in pieces) != box.area()
                or not (region ^ k.Region(box)).is_empty()):
            raise ValueError(f'Incomplete or overlapping partition of {rule} {box}')
        histogram[len(pieces)] += 1
    return dict(exact=sum((got & expected).values()), split_parents=len(parents),
                pieces=sum((got - expected).values()), parents_by_piece_count=dict(sorted(histogram.items())))


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('pdk_root', type=Path)
    p.add_argument('gds', type=Path)
    p.add_argument('reference', type=Path)
    p.add_argument('--actual', type=Path)
    p.add_argument('--verify-splits', action='store_true',
                   help='prove disjoint, complete subdivisions of individual reference markers')
    args = p.parse_args()
    if args.verify_splits and not args.actual:
        p.error('--verify-splits requires --actual')
    vendor = args.pdk_root / f'ihp-sg13cmos5l/libs.ref/sg13cmos5l_sram/gds/{CELL}.gds'
    # Use the CMOS5L technology values loaded by the shuttle run, not the
    # SG13G2 fallback table used for missing keys in the KLayout script.
    deck = args.pdk_root / 'ihp-sg13cmos5l/libs.tech/klayout/python/sg13cmos5l_pycell_lib/sg13cmos5l_tech_mod.json'
    limits = json.loads(deck.read_text())['drc_rules']
    layout, original = k.Layout(), k.Layout()
    layout.read(str(args.gds))
    original.read(str(vendor))
    top = layout.top_cell()
    refs = [i for i in top.each_inst() if i.cell.name == CELL]
    if (layout.dbu != 0.001 or original.dbu != layout.dbu or original.top_cell().name != CELL
            or len(refs) != 6 or any(i.is_complex() or i.size() != 1 for i in refs)):
        raise ValueError('Expected six simple SRAM references with 1 nm database units')
    layers = {(layer.layer, layer.datatype) for db in (original, layout) for layer in db.layer_infos()}
    for layer, dtype in layers:
        if not (polygons(original.top_cell(), layer, dtype) ^ polygons(layout.cell(CELL), layer, dtype)).is_empty():
            raise ValueError(f'SRAM geometry differs at layer {layer}/{dtype}')
    ref = markers(args.reference, CELL)
    if not ref:
        raise ValueError('Expected a non-empty contact reference')
    result = dict(gds_sha256=digest(args.gds), sram_sha256=digest(vendor), rules_sha256=digest(deck),
                  reference_sha256=digest(args.reference), sram_polygon_xor=0, instances=len(refs),
                  per_sram=measure(original.top_cell(), ref, limits))
    if args.actual:
        expected = Counter((r, str(b.transformed(i.trans))) for i in refs for r, b in ref)
        got = Counter((r, str(b)) for r, b in markers(args.actual, top.name))
        # Keep exact rectangle deltas. Magic can split a rectangle on a
        # hierarchy/tile boundary, so also compare union area per rule.
        rules = {rule for rule, _ in expected} | {rule for rule, _ in got}
        differences = {}
        for rule in sorted(rules):
            baseline, actual = k.Region(), k.Region()
            for (label, box) in expected:
                if label == rule:
                    baseline.insert(k.Box.from_s(box))
            for (label, box) in got:
                if label == rule:
                    actual.insert(k.Box.from_s(box))
            differences[rule] = dict(new_nm2=(actual - baseline).area(), missing_nm2=(baseline - actual).area())
        result.update(actual_sha256=digest(args.actual), full_chip_markers=sum(got.values()),
                      reference_markers=sum(expected.values()), exact_rectangle_match=got == expected,
                      new_rectangles=sum((got - expected).values()), missing_rectangles=sum((expected - got).values()),
                      geometry_differences=differences)
        if args.verify_splits:
            result['verified_partition'] = verify_splits(expected, got)
    print(json.dumps(result, indent=2))
    if args.actual and not args.verify_splits and got != expected:
        raise SystemExit('Marker sets differ; investigate before accepting the layout')


if __name__ == '__main__':
    main()
