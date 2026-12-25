"""Separate Magic DRC markers of the foundry SRAM macros from markers of the design.

Builds a reference GDS holding only untouched copies of the PDK SRAM cell, placed
with the exact SREF records of the actual layout. Runs Magic DRC on it with the
same image, magicrc and step settings: either LibreLane's own drc.tcl unchanged
(hierarchical, as in the flow) or agg_magic_reference.tcl, which is the same
script plus a flatten so every SRAM shape is checked. Then compares marker rule
and geometry against the full DRC report of the actual layout. Nothing is
waived: every actual marker that the reference does not reproduce is reported,
and so is every reference marker that disappears.

Subcommands (stdlib only, run with python3 -I):
  placements  SRAM SREFs of the actual top cell, checked against a DEF and LEF.
  reference   Write the reference GDS: PDK SRAM bytes verbatim plus one top cell.
  run         Run Magic DRC on the reference in the pinned image, 1 CPU, capped memory.
  compare     Classify markers as identical, refragmented, new or missing.
  geometry    Check that the SRAM hierarchy inside the actual GDS matches the PDK GDS.
"""
import argparse
from collections import Counter, defaultdict
from hashlib import sha256
import json
from pathlib import Path
import re
import shlex
import struct
import subprocess
import sys

HEADER, BGNLIB, LIBNAME, UNITS, ENDLIB = 0x00, 0x01, 0x02, 0x03, 0x04
BGNSTR, STRNAME, ENDSTR = 0x05, 0x06, 0x07
BOUNDARY, PATH, SREF, AREF, TEXT, LAYER, DATATYPE, WIDTH, XY, ENDEL = range(0x08, 0x12)
SNAME, COLROW, NODE, TEXTTYPE, PRESENTATION, STRING, STRANS, MAG, ANGLE = (
    0x12, 0x13, 0x15, 0x16, 0x17, 0x19, 0x1A, 0x1B, 0x1C)
PATHTYPE, ELFLAGS, PLEX, PROPATTR, PROPVALUE, BOX, BOXTYPE = 0x21, 0x26, 0x2F, 0x2B, 0x2C, 0x2D, 0x2E
BGNEXTN, ENDEXTN = 0x30, 0x31
ELEMENTS = {BOUNDARY, PATH, SREF, AREF, TEXT, NODE, BOX}
CUSTOM_SCRIPT = Path(__file__).with_name("agg_magic_reference.tcl")

# DEF orientation as GDS (reflect about x first, then counterclockwise angle).
DEF_ORIENT = {"N": (False, 0), "W": (False, 90), "S": (False, 180), "E": (False, 270),
              "FS": (True, 0), "FW": (True, 90), "FN": (True, 180), "FE": (True, 270)}


# ---------------------------------------------------------------- GDS records

def records(data):
    """Yield (offset, record type, payload) for each GDS record."""
    pos = 0
    while pos + 4 <= len(data):
        size, rtype = struct.unpack_from(">HB", data, pos)
        if size < 4:
            if size == 0 and not any(data[pos:]):
                return  # zero padding after ENDLIB
            raise ValueError(f"bad GDS record length {size} at {pos}")
        yield pos, rtype, data[pos + 4:pos + size]
        if rtype == ENDLIB:
            return
        pos += size
    raise ValueError("GDS stream ends without ENDLIB")


def real8(raw):
    value = int.from_bytes(raw, "big")
    mantissa = value & ((1 << 56) - 1)
    result = mantissa / (1 << 56) * 16.0 ** (((value >> 56) & 0x7F) - 64)
    return -result if value >> 63 else result


def text(payload):
    return payload.rstrip(b"\0").decode("ascii")


def ints(payload, fmt="i"):
    return struct.unpack(f">{len(payload) // struct.calcsize(fmt)}{fmt}", payload)


def record(rtype, dtype, payload=b""):
    if len(payload) % 2:
        payload += b"\0"
    return struct.pack(">HBB", len(payload) + 4, rtype, dtype) + payload


class Library:
    """Structures of one GDS file. Each element is (raw bytes, [(type, payload)]).

    Structures outside keep (when given) hold only their SREF/AREF elements,
    enough to walk the hierarchy without holding all geometry in memory.
    """

    def __init__(self, data, keep=None):
        self.data, self.units, self.units_raw = data, None, None
        self.structures, self.order, self.endlib = {}, [], None
        current = name = start = element = None
        for pos, rtype, payload in records(data):
            if rtype == UNITS:
                self.units_raw = payload
                self.units = (real8(payload[:8]), real8(payload[8:]))
            elif rtype == STRNAME:
                name = text(payload)
                if name in self.structures:
                    raise ValueError(f"duplicate structure {name}")
                self.order.append(name)
                current = self.structures[name] = []
            elif rtype == ENDSTR:
                current = None
            elif rtype in ELEMENTS:
                start, element = pos, [(rtype, payload)]
            elif rtype == ENDEL:
                if keep is None or name in keep or element[0][0] in (SREF, AREF):
                    current.append((data[start:pos + 4 + len(payload)], element))
                element = None
            elif element is not None:
                element.append((rtype, payload))
            elif rtype == ENDLIB:
                self.endlib = pos

    @classmethod
    def read(cls, path, keep=None):
        return cls(Path(path).read_bytes(), keep)

    def children(self, name):
        return [text(p) for _, recs in self.structures[name] if recs[0][0] in (SREF, AREF)
                for t, p in recs if t == SNAME]

    def reachable(self, name):
        seen, stack = set(), [name]
        while stack:
            cell = stack.pop()
            if cell in seen:
                continue
            if cell not in self.structures:
                raise ValueError(f"structure {cell} is referenced but not defined")
            seen.add(cell)
            stack.extend(self.children(cell))
        return seen

    def tops(self):
        referenced = {child for name in self.order for child in self.children(name)}
        return [name for name in self.order if name not in referenced]


def sref_info(element):
    """Transform of one SREF element: name, origin (dbu), reflect, angle, mag."""
    raw, recs = element
    fields = dict(name=None, xy=None, reflect=False, angle=0.0, mag=1.0, absolute=False, raw=raw)
    for rtype, payload in recs:
        if rtype == SNAME:
            fields["name"] = text(payload)
        elif rtype == XY:
            fields["xy"] = list(ints(payload))
        elif rtype == STRANS:
            flags = struct.unpack(">H", payload)[0]
            fields["reflect"] = bool(flags & 0x8000)
            fields["absolute"] = bool(flags & 0x0006)
        elif rtype == ANGLE:
            fields["angle"] = real8(payload)
        elif rtype == MAG:
            fields["mag"] = real8(payload)
    return fields


# ---------------------------------------------------------------- transforms

def apply(trans, x, y):
    """Point through a GDS transform (reflect about x, magnify, rotate, shift)."""
    if trans["reflect"]:
        y = -y
    x, y = x * trans["mag"], y * trans["mag"]
    angle = trans["angle"] % 360
    quarter = round(angle / 90)
    if abs(angle - 90 * quarter) > 1e-9:
        raise ValueError(f"non-Manhattan angle {angle}")
    for _ in range(quarter % 4):
        x, y = -y, x
    return x + trans["xy"][0], y + trans["xy"][1]


def invert_point(trans, x, y):
    x, y = x - trans["xy"][0], y - trans["xy"][1]
    for _ in range(round((trans["angle"] % 360) / 90) % 4):
        x, y = y, -x
    x, y = x / trans["mag"], y / trans["mag"]
    return (x, -y) if trans["reflect"] else (x, y)


def box_through(trans, box, point=apply):
    xs, ys = zip(*(point(trans, x, y) for x in box[0::2] for y in box[1::2]))
    return (min(xs), min(ys), max(xs), max(ys))


def def_placements(def_path, cell):
    """Instances of cell in a DEF: name -> (x, y, orientation), in DEF units."""
    text_ = Path(def_path).read_text()
    units = int(re.search(r"UNITS\s+DISTANCE\s+MICRONS\s+(\d+)", text_).group(1))
    found = {}
    pattern = re.compile(r"-\s+(\S+)\s+" + re.escape(cell) +
                         r"\s[^;]*?\+\s+(?:FIXED|PLACED|COVER)\s+\(\s*(-?\d+)\s+(-?\d+)\s*\)\s+(\w+)")
    for match in pattern.finditer(text_):
        found[match.group(1).replace("\\", "")] = (int(match.group(2)), int(match.group(3)), match.group(4))
    return units, found


def lef_box(lef_path, cell):
    """(origin x, origin y, width, height) of a LEF macro, in microns."""
    body = re.search(r"MACRO\s+" + re.escape(cell) + r"\b(.*?)END\s+" + re.escape(cell),
                     Path(lef_path).read_text(), re.S).group(1)
    origin = re.search(r"ORIGIN\s+(\S+)\s+(\S+)\s*;", body)
    size = re.search(r"SIZE\s+(\S+)\s+BY\s+(\S+)\s*;", body)
    ox, oy = (float(origin.group(1)), float(origin.group(2))) if origin else (0.0, 0.0)
    return ox, oy, float(size.group(1)), float(size.group(2))


def expected_sref(location, orientation, lef, def_units, dbu_um):
    """GDS SREF transform that LEF/DEF placement semantics imply."""
    reflect, angle = DEF_ORIENT[orientation]
    ox, oy, width, height = lef
    scale = 1.0 / dbu_um  # dbu per micron
    trans = dict(xy=[0, 0], reflect=reflect, angle=angle, mag=1.0)
    corner = box_through(trans, (-ox * scale, -oy * scale, (width - ox) * scale, (height - oy) * scale))
    to_dbu = scale / def_units
    return [round(location[0] * to_dbu - corner[0]), round(location[1] * to_dbu - corner[1])], reflect, angle


# ---------------------------------------------------------------- placements

def find_placements(lib, cell, top=None):
    tops = [top] if top else lib.tops()
    if len(tops) != 1:
        raise SystemExit(f"expected one top cell, found {tops}")
    top = tops[0]
    found = []
    for element in lib.structures[top]:
        info = sref_info(element)
        if info["name"] != cell:
            continue
        if element[1][0][0] == AREF:
            raise SystemExit(f"{cell} is placed as an AREF in {top}; not supported")
        found.append(info)
    if not found:
        names = sorted({str(sref_info(e)["name"]) for e in lib.structures[top]})
        hint = [n for n in names if "RM_" in n or "SRAM" in n.upper()]
        raise SystemExit(f"no SREF of {cell} in {top}; similar: {hint[:10]}")
    for info in found:
        if info["absolute"] or info["mag"] != 1.0:
            raise SystemExit(f"unsupported SREF transform at {info['xy']}")
    return top, found


def outline(info, lef, dbu_um):
    ox, oy, width, height = lef
    scale = 1.0 / dbu_um
    return box_through(info, (-ox * scale, -oy * scale, (width - ox) * scale, (height - oy) * scale))


def check_against_def(found, def_path, lef, cell, dbu_um):
    """Every DEF instance must match exactly one SREF, and the reverse."""
    def_units, placed = def_placements(def_path, cell)
    unmatched = list(found)
    matches, problems = {}, []
    for name, (x, y, orient) in sorted(placed.items()):
        xy, reflect, angle = expected_sref((x, y), orient, lef, def_units, dbu_um)
        hit = [i for i in unmatched if i["xy"] == xy and i["reflect"] == reflect
               and abs(i["angle"] % 360 - angle) < 1e-9]
        if len(hit) != 1:
            problems.append(f"{name} {orient} at ({x}, {y}) has {len(hit)} matching SREFs")
            continue
        unmatched.remove(hit[0])
        matches[name] = hit[0]
    problems += [f"SREF at {i['xy']} has no DEF instance" for i in unmatched]
    return matches, problems


def placement_report(args):
    lib = Library.read(args.gds, keep=set())
    dbu_um = lib.units[1] / 1e-6
    top, found = find_placements(lib, args.cell, args.top)
    lef = lef_box(args.lef, args.cell) if args.lef else None
    names = {}
    report = dict(gds=str(args.gds), top=top, cell=args.cell, units=lib.units, def_checks=[])
    for def_path in args.def_ or []:
        matches, problems = check_against_def(found, def_path, lef, args.cell, dbu_um)
        report["def_checks"].append(dict(def_=str(def_path), matched=len(matches), problems=problems))
        names.update({id(info): name for name, info in matches.items()})
    report["instances"] = [
        dict(name=names.get(id(i)), xy=i["xy"], reflect=i["reflect"], angle=i["angle"],
             outline_um=[round(v * dbu_um, 4) for v in outline(i, lef, dbu_um)] if lef else None,
             sref_sha256=sha256(i["raw"]).hexdigest())
        for i in found]
    return report, found, lib


# ---------------------------------------------------------------- reference GDS

def write_reference(pdk_gds, found, cell, top, out, context=()):
    """PDK GDS bytes unchanged, plus one top structure with the actual SREF records.

    context: raw top-level elements of the actual layout to copy as well.
    """
    pdk_bytes = Path(pdk_gds).read_bytes()
    pdk = Library(pdk_bytes, keep=set())
    if cell not in pdk.structures:
        raise SystemExit(f"{cell} not defined in {pdk_gds}")
    if top in pdk.structures:
        raise SystemExit(f"top name {top} collides with a PDK structure")
    stamp = struct.pack(">12h", 2000, 1, 1, 0, 0, 0, 2000, 1, 1, 0, 0, 0)
    body = record(BGNSTR, 2, stamp) + record(STRNAME, 6, top.encode())
    for info in found:
        body += info["raw"]
    body += b"".join(context)
    body += record(ENDSTR, 0)
    Path(out).write_bytes(pdk_bytes[:pdk.endlib] + body + record(ENDLIB, 0))
    return pdk


def reference(args):
    report, found, lib = placement_report(args)
    problems = [p for check in report["def_checks"] for p in check["problems"]]
    if problems:
        raise SystemExit("placement mismatch:\n  " + "\n  ".join(problems))
    if args.expect and len(found) != args.expect:
        raise SystemExit(f"expected {args.expect} SREFs of {args.cell}, found {len(found)}")
    context = []
    if args.context_halo is not None:
        context, report["context"] = top_context(lib, report["top"], found, args, dbu_um=lib.units[1] / 1e-6)
    pdk = write_reference(args.pdk_gds, found, args.cell, args.name or report["top"], args.out, context)
    if pdk.units_raw != lib.units_raw:
        Path(args.out).unlink()
        raise SystemExit(f"GDS units differ: PDK {pdk.units}, actual {lib.units}")
    # Read the result back: the copied cell must be byte for byte the PDK stream.
    ref_bytes = Path(args.out).read_bytes()
    pdk_bytes = Path(args.pdk_gds).read_bytes()
    assert ref_bytes[:pdk.endlib] == pdk_bytes[:pdk.endlib]
    top = args.name or report["top"]
    ref = Library(ref_bytes, keep={top})
    _, again = find_placements(ref, args.cell)
    assert [i["raw"] for i in again] == [i["raw"] for i in found]
    assert [raw for raw, _ in ref.structures[top]] == [i["raw"] for i in found] + context
    report.update(reference=str(args.out), pdk_gds=str(args.pdk_gds),
                  sha256=dict(reference=sha256(ref_bytes).hexdigest(),
                              pdk_gds=sha256(pdk_bytes).hexdigest(),
                              actual_gds=sha256(lib.data).hexdigest()),
                  pdk_prefix_bytes=pdk.endlib, reference_tops=ref.tops())
    drawn = cell_bbox(Library(pdk_bytes), args.cell)
    lef = lef_box(args.lef, args.cell)
    report["drawn_bbox_um"] = [round(v * lib.units[1] / 1e-6, 6) for v in drawn]
    report["lef_box_um"] = [-lef[0], -lef[1], lef[2] - lef[0], lef[3] - lef[1]]
    report["drawn_within_lef"] = all(
        (a >= b - 1e-9) if k < 2 else (a <= b + 1e-9)
        for k, (a, b) in enumerate(zip(report["drawn_bbox_um"], report["lef_box_um"])))
    return report


def top_context(lib, top, found, args, dbu_um):
    """Top-level shapes of the actual layout that reach within halo of a macro outline.

    Not a baseline: this copies design geometry, to test whether the design's own
    shapes over the macros cause markers. Instances other than the macro are not
    copied; their count near the macros is reported so the gap is visible.
    """
    full = Library(lib.data, keep={top})
    halo = args.context_halo / dbu_um
    lef = lef_box(args.lef, args.cell)
    regions = [outline(i, lef, dbu_um) for i in found]
    regions = [(b[0] - halo, b[1] - halo, b[2] + halo, b[3] + halo) for b in regions]
    copied, layers, near_instances = [], Counter(), Counter()
    for raw, recs in full.structures[top]:
        kind, fields = recs[0][0], {t: p for t, p in recs}
        xy = ints(fields.get(XY, b""))
        if not xy:
            continue
        grow = abs(ints(fields[WIDTH])[0]) / 2 if kind == PATH and WIDTH in fields else 0
        box = (min(xy[0::2]) - grow, min(xy[1::2]) - grow, max(xy[0::2]) + grow, max(xy[1::2]) + grow)
        if not any(box[0] <= r[2] and r[0] <= box[2] and box[1] <= r[3] and r[1] <= box[3] for r in regions):
            continue
        if kind in (SREF, AREF):
            name = sref_info((raw, recs))["name"]
            if name != args.cell:
                near_instances[name] += 1  # origin within reach; extent not checked
            continue
        layer = ints(fields[LAYER], "h")[0] if LAYER in fields else None
        dtype = fields.get(DATATYPE, fields.get(TEXTTYPE, fields.get(BOXTYPE)))
        layers[f"{layer}/{ints(dtype, 'h')[0] if dtype else 0}"] += 1
        copied.append(raw)
    return copied, dict(halo_um=args.context_halo, shapes=len(copied), by_layer=dict(sorted(layers.items())),
                        instances_near_not_copied=dict(near_instances.most_common()))


def cell_bbox(lib, name, memo=None):
    """Drawn extent of a cell in dbu (paths widened by half their width on all sides)."""
    memo = {} if memo is None else memo
    if name in memo:
        return memo[name]
    boxes = []
    for _, recs in lib.structures[name]:
        fields = {t: p for t, p in recs}
        kind = recs[0][0]
        xy = ints(fields.get(XY, b""))
        if kind in (BOUNDARY, BOX, PATH) and xy:
            grow = abs(ints(fields[WIDTH])[0]) // 2 + 1 if kind == PATH and WIDTH in fields else 0
            boxes.append((min(xy[0::2]) - grow, min(xy[1::2]) - grow,
                          max(xy[0::2]) + grow, max(xy[1::2]) + grow))
        elif kind in (SREF, AREF):
            info = sref_info((None, recs))
            child = cell_bbox(lib, info["name"], memo)
            if child is None:
                continue
            if kind == SREF:
                boxes.append(box_through(info, child))
                continue
            cols, rows = ints(fields[COLROW], "h")
            (x0, y0), (cx, cy), (rx, ry) = zip(xy[0::2], xy[1::2])
            for i, j in ((0, 0), (cols - 1, 0), (0, rows - 1), (cols - 1, rows - 1)):
                shift = dict(info, xy=[x0 + (cx - x0) * i // cols + (rx - x0) * j // rows,
                                       y0 + (cy - y0) * i // cols + (ry - y0) * j // rows])
                boxes.append(box_through(shift, child))
    memo[name] = None if not boxes else (
        min(b[0] for b in boxes), min(b[1] for b in boxes),
        max(b[2] for b in boxes), max(b[3] for b in boxes))
    return memo[name]


# ---------------------------------------------------------------- Magic run

def tcl_env(path):
    values = {}
    for line in Path(path).read_text().splitlines():
        match = re.match(r"set ::env\((\w+)\) (.*)$", line)
        if match:
            values[match.group(1)] = match.group(2).strip('"')
    return values


def image_from(ihp_sh):
    match = re.search(r"^\s*export image=(\S+)", Path(ihp_sh).read_text(), re.M)
    if not match or "@sha256:" not in match.group(1):
        raise SystemExit(f"no pinned image digest in {ihp_sh}")
    return match.group(1)


def magic_command(args):
    step = Path(args.actual_step)
    words = shlex.split((step / "COMMANDS").read_text())
    if words[:3] != ["magic", "-dnull", "-noconsole"] or words[3] != "-rcfile" or len(words) != 6:
        raise SystemExit(f"unexpected Magic command in {step / 'COMMANDS'}: {words}")
    rcfile, wrapper = Path(words[4]), words[5]
    if not wrapper.endswith("/magic/wrapper.tcl"):
        raise SystemExit(f"unexpected wrapper {wrapper}")
    scripts = wrapper[:-len("/magic/wrapper.tcl")]
    env = tcl_env(step / "_env.tcl")
    if env.get("STEP_ID") != "Magic.DRC" or env.get("MAGIC_DRC_USE_GDS") != "1":
        raise SystemExit("actual step is not Magic.DRC on GDS")
    if env.get("MAGIC_DRC_MAGLEFS") or env.get("MAGIC_GDS_FLATGLOB"):
        raise SystemExit("actual step uses MAGLEFS or FLATGLOB; the reference would need them too")
    pdk_root = Path(args.pdk_root) if args.pdk_root else rcfile.parents[3]
    pdk = args.pdk or rcfile.parents[2].name
    work = Path(args.work).resolve()
    gds = Path(args.gds).resolve()
    if not gds.is_relative_to(work):
        raise SystemExit("reference GDS must be inside the work directory")
    if step.resolve().is_relative_to(work) or work.is_relative_to(step.resolve()):
        raise SystemExit("work directory must be separate from the actual step")
    image = image_from(args.ihp_sh)
    out = work / "step"
    env_in = work / "env.tcl"
    original = (step / "_env.tcl").read_text()
    overrides = f"\n# agg_magic_compare: only the GDS differs from the actual step\nset ::env(CURRENT_GDS) {gds}\n"
    script = f"{scripts}/magic/drc.tcl"
    if args.flatten or args.custom_script:
        # Same settings as drc.tcl; optionally flattened so every SRAM shape is
        # checked, not only where hierarchical DRC sees an interaction.
        script = str(work / CUSTOM_SCRIPT.name)
        overrides += f"set ::env(AGG_MAGIC_FLATTEN) {int(bool(args.flatten))}\n"
    command = [
        "podman", "run", "--rm", "--network=none", f"--memory={args.memory}",
        f"--memory-swap={args.memory}", f"--cpus={args.cpus}",
        "-v", f"{pdk_root}:{pdk_root}:ro", "-v", f"{work}:{work}", "-w", str(work),
        "-e", f"PDK_ROOT={pdk_root}", "-e", f"PDK={pdk}", "-e", f"STEP_DIR={out}",
        "-e", "STEP_ID=Magic.DRC", "-e", f"SCRIPTS_DIR={scripts}",
        "-e", f"_TCL_ENV_IN={env_in}", "-e", f"_MAGIC_SCRIPT={script}",
        "-e", f"MACRO_GDS_FILES={env.get('MACRO_GDS_FILES', '')}",
        image, *words[:5], wrapper]
    return command, dict(env_in=env_in, env_text=original + overrides, out=out, image=image,
                         design=env["DESIGN_NAME"], rcfile=str(rcfile), script=script)


def run_magic(args):
    command, info = magic_command(args)
    report = dict(command=command, image=info["image"], design=info["design"],
                  rcfile=info["rcfile"], drc_script=info["script"], flatten=args.flatten,
                  gds_sha256=sha256(Path(args.gds).read_bytes()).hexdigest())
    if args.dry_run:
        return report
    if info["out"].exists():
        raise SystemExit(f"{info['out']} exists; use a fresh work directory")
    (info["out"] / "reports").mkdir(parents=True)
    info["env_in"].write_text(info["env_text"])
    if info["script"].startswith(str(Path(args.work).resolve())):
        Path(info["script"]).write_bytes(CUSTOM_SCRIPT.read_bytes())
        report["drc_script_sha256"] = sha256(CUSTOM_SCRIPT.read_bytes()).hexdigest()
    log = info["out"] / "magic-drc.log"
    with log.open("w") as stream:
        result = subprocess.run(command, stdout=stream, stderr=subprocess.STDOUT)
    actual_log = Path(args.actual_step) / "magic-drc.log"
    version = lambda path: next((l for l in path.read_text(errors="replace").splitlines()
                                  if l.startswith("Magic ")), None)
    report.update(returncode=result.returncode, log=str(log),
                  magic_version=version(log), actual_magic_version=version(actual_log),
                  report=str(info["out"] / "reports" / "drc.magic.rpt"),
                  env_tcl_sha256=sha256(info["env_in"].read_bytes()).hexdigest())
    if result.returncode or report["magic_version"] != report["actual_magic_version"]:
        print(json.dumps(report, indent=1))
        raise SystemExit("Magic run failed or Magic version differs")
    return report


# ---------------------------------------------------------------- reports

def parse_report(path):
    """Magic report from LibreLane drc.tcl: Counter of (rule, rect in nm), plus COUNT."""
    lines = Path(path).read_text().splitlines()
    markers, count, rule = Counter(), None, None
    i = 2  # cell name, rule line
    coord = re.compile(r"^\s*(-?[\d.]+)um\s+(-?[\d.]+)um\s+(-?[\d.]+)um\s+(-?[\d.]+)um\s*$")
    dashes = "-" * 40
    if len(lines) < 2 or lines[1] != dashes:
        raise ValueError(f"{path} is not a Magic DRC report")
    while i < len(lines):
        line = lines[i]
        if line.startswith("[INFO] COUNT:"):
            count = int(line.split(":")[1])
        elif line.startswith("[INFO]") or not line:
            pass
        elif line == dashes:
            rule = None
        elif (match := coord.match(line)) and rule is not None:
            markers[(rule, tuple(round(float(v) * 1000) for v in match.groups()))] += 1
        elif rule is None and i + 1 < len(lines) and lines[i + 1] == dashes:
            rule = line
            i += 1
        else:
            raise ValueError(f"{path}:{i + 1}: unexpected line {line!r}")
        i += 1
    if count is None or count != sum(markers.values()):
        raise ValueError(f"{path}: COUNT {count} but {sum(markers.values())} markers parsed")
    return markers


class Index:
    """Rectangles of one marker set, bucketed by rule and grid square."""

    def __init__(self, markers, grid=10000):
        self.grid, self.buckets = grid, defaultdict(list)
        for rule, rect in markers:
            for key in self.keys(rect):
                self.buckets[(rule, *key)].append(rect)

    def keys(self, rect):
        g = self.grid
        for gx in range(rect[0] // g, rect[2] // g + 1):
            for gy in range(rect[1] // g, rect[3] // g + 1):
                yield gx, gy

    def overlapping(self, rule, rect):
        found = set()
        for key in self.keys(rect):
            for other in self.buckets.get((rule, *key), ()):
                if other[0] < rect[2] and rect[0] < other[2] and other[1] < rect[3] and rect[1] < other[3]:
                    found.add(other)
        return found


def union_area(rects):
    xs = sorted({x for r in rects for x in (r[0], r[2])})
    ys = sorted({y for r in rects for y in (r[1], r[3])})
    area = 0
    for x0, x1 in zip(xs, xs[1:]):
        for y0, y1 in zip(ys, ys[1:]):
            if any(r[0] <= x0 and x1 <= r[2] and r[1] <= y0 and y1 <= r[3] for r in rects):
                area += (x1 - x0) * (y1 - y0)
    return area


def covered(rule, rect, index):
    """True when the same-rule markers of the other set cover this rectangle completely."""
    area = (rect[2] - rect[0]) * (rect[3] - rect[1])
    if area <= 0:
        return False
    clipped = [(max(o[0], rect[0]), max(o[1], rect[1]), min(o[2], rect[2]), min(o[3], rect[3]))
               for o in index.overlapping(rule, rect)]
    return bool(clipped) and union_area(clipped) == area


def contains(box, rect):
    return box[0] <= rect[0] and rect[2] <= box[2] and box[1] <= rect[1] and rect[3] <= box[3]


def locate(rect, outlines):
    """Where a marker lies against the macros, as (name, LEF box, drawn box) in nm.

    inside:<name>     within the LEF outline
    edge:<name>       beyond the LEF outline but within the drawn macro extent
    straddles:<names> partly over a macro, partly over top-level area
    outside           clear of every macro
    """
    hits = []
    for name, box, drawn in outlines:
        if contains(box, rect):
            return f"inside:{name}"
        if drawn and contains(drawn, rect):
            return f"edge:{name}"
        outer = drawn or box
        if rect[0] < outer[2] and outer[0] < rect[2] and rect[1] < outer[3] and outer[1] < rect[3]:
            hits.append(name)
    return f"straddles:{'+'.join(hits)}" if hits else "outside"


def classify(markers, other):
    """Split one marker set against the other: identical, refragmented, unmatched.

    refragmented: no exact counterpart, but the other set's markers of the same
    rule cover the rectangle completely (Magic tiles the same error differently).
    Surplus exact duplicates are unmatched, not refragmented.
    """
    index = Index(other)
    result = dict(identical=Counter(), refragmented=Counter(), unmatched=Counter())
    for (rule, rect), n in markers.items():
        same = min(n, other.get((rule, rect), 0))
        if same:
            result["identical"][(rule, rect)] += same
        if n > same:
            kind = "refragmented" if not same and covered(rule, rect, index) else "unmatched"
            result[kind][(rule, rect)] += n - same
    return result


def summarise(counter, outlines, sample=5):
    by_rule, by_place = Counter(), Counter()
    examples = defaultdict(list)
    for (rule, rect), n in sorted(counter.items()):
        place = locate(rect, outlines)
        region = place.split(":")[0]
        by_rule[rule] += n
        by_place[f"{region}|{rule}"] += n
        if len(examples[(region, rule)]) < sample:
            examples[(region, rule)].append([v / 1000 for v in rect] + [place])
    return dict(total=sum(counter.values()), by_rule=dict(by_rule.most_common()),
                by_region_rule=dict(sorted(by_place.items())),
                examples={f"{r}|{rule}": v for (r, rule), v in sorted(examples.items())})


def instance_consistency(reference, outlines_trans):
    """Reference markers of each SRAM, mapped back to cell coordinates, compared to the first."""
    local = {}
    for name, box, trans in outlines_trans:
        local[name] = Counter()
        for (rule, rect), n in reference.items():
            if box[0] <= rect[0] and rect[2] <= box[2] and box[1] <= rect[1] and rect[3] <= box[3]:
                cell_box = tuple(round(v) for v in box_through(trans, rect, invert_point))
                local[name][(rule, cell_box)] += n
    names = list(local)
    first = local[names[0]] if names else Counter()
    return {name: dict(markers=sum(c.values()),
                       same_as_first=c == first,
                       only_here=sum((c - first).values()),
                       only_in_first=sum((first - c).values()))
            for name, c in local.items()}


def compare(args):
    actual, reference_markers = parse_report(args.actual), parse_report(args.reference)
    placement = json.loads(Path(args.placements).read_text())
    dbu_um = placement["units"][1] / 1e-6
    outlines, outlines_trans = [], []
    for k, inst in enumerate(placement["instances"]):
        name = inst["name"] or f"sref{k}"
        box = tuple(round(v * 1000) for v in inst["outline_um"])
        trans = dict(xy=[v * dbu_um * 1000 for v in inst["xy"]], reflect=inst["reflect"],
                     angle=inst["angle"], mag=1.0)
        drawn = placement.get("drawn_bbox_um")
        if drawn:
            drawn = tuple(round(v) for v in box_through(trans, [v * 1000 for v in drawn]))
        outlines.append((name, box, drawn))
        outlines_trans.append((name, box, trans))
    forward = classify(actual, reference_markers)
    backward = classify(reference_markers, actual)
    new, missing = forward["unmatched"], backward["unmatched"]
    new_summary = summarise(new, outlines, args.sample)
    regions = Counter()
    for (rule, rect), n in new.items():
        regions[locate(rect, outlines).split(":")[0]] += n
    actual_regions, actual_rules = Counter(), Counter()
    for (rule, rect), n in actual.items():
        actual_regions[locate(rect, outlines).split(":")[0]] += n
        actual_rules[rule] += n
    report = dict(
        actual=dict(path=str(args.actual), markers=sum(actual.values()),
                    by_region=dict(actual_regions), by_rule=dict(actual_rules.most_common())),
        reference=dict(path=str(args.reference), markers=sum(reference_markers.values()),
                       by_rule=dict(Counter(rule for rule, _ in reference_markers.elements()).most_common())),
        outlines_um={name: [v / 1000 for v in box] for name, box, _ in outlines},
        drawn_um={name: drawn and [v / 1000 for v in drawn] for name, _, drawn in outlines},
        identical=sum(forward["identical"].values()),
        actual_refragmented=summarise(forward["refragmented"], outlines, args.sample),
        reference_refragmented=summarise(backward["refragmented"], outlines, args.sample),
        new=new_summary,
        new_by_region=dict(regions),
        top_level_uncovered=regions["outside"] + regions["straddles"],
        new_beyond_lef_within_drawn=regions["edge"],
        missing=summarise(missing, outlines, args.sample),
        reference_outside_outlines=sum(n for (rule, rect), n in reference_markers.items()
                                       if not locate(rect, outlines).startswith("inside")),
        reference_instances=instance_consistency(reference_markers, outlines_trans),
    )
    report["verdict"] = (
        "reference reproduces every actual marker and nothing else" if not new and not missing
        else f"{sum(new.values())} actual markers not reproduced by the reference, "
             f"{sum(missing.values())} reference markers absent from the actual run")
    report["allow_missing"] = args.allow_missing
    if args.details:
        with open(args.details, "w") as stream:
            stream.write("kind\trule\tllx_um\tlly_um\turx_um\tury_um\tcount\tlocation\n")
            for kind, counter in (("new", new), ("missing", missing),
                                  ("actual_refragmented", forward["refragmented"]),
                                  ("reference_refragmented", backward["refragmented"])):
                for (rule, rect), n in sorted(counter.items()):
                    coords = "\t".join(f"{v / 1000:.3f}" for v in rect)
                    stream.write(f"{kind}\t{rule}\t{coords}\t{n}\t{locate(rect, outlines)}\n")
    return report


# ---------------------------------------------------------------- geometry

def canonical_polygon(points):
    if len(points) > 1 and points[0] == points[-1]:
        points = points[:-1]
    changed = True
    while changed and len(points) > 2:
        changed = False
        kept = []
        for i, p in enumerate(points):
            prev, nxt = points[i - 1], points[(i + 1) % len(points)]
            if p == prev:
                changed = True
                continue
            if (p[0] - prev[0]) * (nxt[1] - p[1]) == (p[1] - prev[1]) * (nxt[0] - p[0]):
                changed = True  # collinear or spike
                continue
            kept.append(p)
        points = kept
    if not points:
        return ()
    area = sum(a[0] * b[1] - b[0] * a[1] for a, b in zip(points, points[1:] + points[:1]))
    if area < 0:
        points = points[::-1]
    start = points.index(min(points))
    return tuple(points[start:] + points[:start])


def canonical(element):
    """Geometry of one element without stream-writer details (point order, records)."""
    recs = element[1]
    kind = recs[0][0]
    fields = {t: p for t, p in recs}
    layer = ints(fields[LAYER], "h")[0] if LAYER in fields else None
    xy = ints(fields.get(XY, b""))
    points = list(zip(xy[0::2], xy[1::2]))
    strans = struct.unpack(">H", fields[STRANS])[0] if STRANS in fields else 0
    mag = real8(fields[MAG]) if MAG in fields else 1.0
    angle = real8(fields[ANGLE]) % 360 if ANGLE in fields else 0.0
    if kind in (BOUNDARY, BOX):
        dtype = ints(fields.get(DATATYPE, fields.get(BOXTYPE, b"\0\0")), "h")[0]
        return ("polygon", layer, dtype, canonical_polygon(points))
    if kind == PATH:
        return ("path", layer, ints(fields[DATATYPE], "h")[0],
                ints(fields[PATHTYPE], "h")[0] if PATHTYPE in fields else 0,
                ints(fields[WIDTH])[0] if WIDTH in fields else 0,
                ints(fields[BGNEXTN])[0] if BGNEXTN in fields else 0,
                ints(fields[ENDEXTN])[0] if ENDEXTN in fields else 0, tuple(points))
    if kind == TEXT:
        return ("text", layer, ints(fields[TEXTTYPE], "h")[0], text(fields[STRING]),
                tuple(points), strans & 0x8000, mag, angle)
    if kind in (SREF, AREF):
        return ("ref", text(fields[SNAME]), strans & 0x8006, mag, angle,
                ints(fields[COLROW], "h") if COLROW in fields else None, tuple(points))
    return ("other", kind, tuple(sorted(fields.items())))


def geometry(args):
    pdk = Library.read(args.pdk_gds)
    cells = pdk.reachable(args.cell)
    actual = Library.read(args.actual_gds, keep=cells)
    if actual.units_raw != pdk.units_raw:
        raise SystemExit(f"GDS units differ: PDK {pdk.units}, actual {actual.units}")
    actual_cells = actual.reachable(args.cell)
    report = dict(pdk_gds=str(args.pdk_gds), actual_gds=str(args.actual_gds), cell=args.cell,
                  cells_in_pdk=len(cells), cells_in_actual=len(actual_cells),
                  only_in_pdk=sorted(cells - actual_cells), only_in_actual=sorted(actual_cells - cells),
                  elements_pdk=0, elements_actual=0, differing_cells={})
    for name in sorted(cells & actual_cells):
        mine = Counter(canonical(e) for e in pdk.structures[name])
        theirs = Counter(canonical(e) for e in actual.structures[name])
        report["elements_pdk"] += sum(mine.values())
        report["elements_actual"] += sum(theirs.values())
        if mine != theirs:
            lost, extra = mine - theirs, theirs - mine
            report["differing_cells"][name] = dict(
                only_in_pdk=sum(lost.values()), only_in_actual=sum(extra.values()),
                examples_pdk=[repr(k)[:200] for k in list(lost)[:3]],
                examples_actual=[repr(k)[:200] for k in list(extra)[:3]])
    report["identical"] = not (report["only_in_pdk"] or report["only_in_actual"]
                               or report["differing_cells"])
    return report


# ---------------------------------------------------------------- CLI

def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = parser.add_subparsers(dest="command", required=True)
    cell = dict(default="RM_IHPSG13_1P_256x16_c2_bm_bist")

    def placement_args(p):
        p.add_argument("--gds", required=True, type=Path, help="actual layout GDS (the one Magic read)")
        p.add_argument("--cell", **cell)
        p.add_argument("--top")
        p.add_argument("--lef", type=Path, required=True, help="macro LEF for the outline")
        p.add_argument("--def", dest="def_", type=Path, action="append",
                       help="DEF to check placements against (repeatable)")

    p = sub.add_parser("placements")
    placement_args(p)
    p = sub.add_parser("reference")
    placement_args(p)
    p.add_argument("--pdk-gds", required=True, type=Path)
    p.add_argument("--out", required=True, type=Path)
    p.add_argument("--name", help="top cell name (default: actual top name)")
    p.add_argument("--expect", type=int, help="required number of SRAM instances")
    p.add_argument("--context-halo", type=float, metavar="UM",
                   help="experiment, not a baseline: also copy actual top-level shapes "
                        "within UM of a macro outline")
    p = sub.add_parser("run")
    p.add_argument("--actual-step", required=True, type=Path, help="actual Magic.DRC step directory")
    p.add_argument("--gds", required=True, type=Path)
    p.add_argument("--work", required=True, type=Path)
    p.add_argument("--ihp-sh", required=True, type=Path, help="ihp.sh holding the pinned image")
    p.add_argument("--pdk-root")
    p.add_argument("--pdk")
    p.add_argument("--flatten", action="store_true",
                   help="flatten the reference before DRC (agg_magic_reference.tcl)")
    p.add_argument("--custom-script", action="store_true",
                   help="use agg_magic_reference.tcl without flattening (control run)")
    p.add_argument("--memory", default="1500m")
    p.add_argument("--cpus", default="1")
    p.add_argument("--dry-run", action="store_true")
    p = sub.add_parser("compare")
    p.add_argument("--actual", required=True, type=Path, help="drc.magic.rpt of the actual layout")
    p.add_argument("--reference", required=True, type=Path, help="drc.magic.rpt of the reference")
    p.add_argument("--placements", required=True, type=Path, help="JSON from placements/reference")
    p.add_argument("--details", type=Path, help="TSV of every marker that is not identical")
    p.add_argument("--sample", type=int, default=3)
    p.add_argument("--allow-missing", action="store_true",
                   help="reference is a superset (flattened); list missing markers without failing")
    p = sub.add_parser("geometry")
    p.add_argument("--actual-gds", required=True, type=Path)
    p.add_argument("--pdk-gds", required=True, type=Path)
    p.add_argument("--cell", **cell)
    p.add_argument("--json", type=Path)
    for p in sub.choices.values():
        if "--json" not in p._option_string_actions:
            p.add_argument("--json", type=Path, help="write the report here as well")
    args = parser.parse_args(argv)

    if args.command == "placements":
        report = placement_report(args)[0]
    elif args.command == "reference":
        report = reference(args)
    elif args.command == "run":
        report = run_magic(args)
    elif args.command == "compare":
        report = compare(args)
    else:
        report = geometry(args)
    out = json.dumps(report, indent=1, default=str)
    if args.json:
        args.json.write_text(out + "\n")
        summary = report.get("verdict", report.get("identical", report.get("report", "")))
        print(f"{args.command}: wrote {args.json} {summary}".rstrip())
    else:
        print(out)
    if args.command == "placements":
        return int(any(c["problems"] for c in report["def_checks"]))
    if args.command == "compare":
        return int(bool(report["new"]["total"] or
                        (report["missing"]["total"] and not args.allow_missing)))
    if args.command == "geometry":
        return int(not report["identical"])
    return 0


if __name__ == "__main__":
    sys.exit(main())
