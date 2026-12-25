"""Checks of tools/agg_magic_compare.py on small synthetic GDS, DEF, LEF and reports."""
from collections import Counter
import json
from pathlib import Path
import struct
import sys
import tempfile
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "tools"))
import agg_magic_compare as amc  # noqa: E402


def real8(value):
    if value == 0:
        return bytes(8)
    sign, value, exponent = (1 << 63) if value < 0 else 0, abs(value), 64
    while value >= 1:
        value, exponent = value / 16, exponent + 1
    while value < 1 / 16:
        value, exponent = value * 16, exponent - 1
    return (sign | exponent << 56 | round(value * (1 << 56))).to_bytes(8, "big")


def rec(rtype, dtype, payload=b""):
    return amc.record(rtype, dtype, payload)


def boundary(layer, points):
    xy = struct.pack(f">{2 * len(points)}i", *(v for p in points for v in p))
    return (rec(amc.BOUNDARY, 0) + rec(amc.LAYER, 2, struct.pack(">h", layer))
            + rec(amc.DATATYPE, 2, struct.pack(">h", 0)) + rec(amc.XY, 3, xy) + rec(amc.ENDEL, 0))


def sref(name, x, y, reflect=False, angle=0.0):
    body = rec(amc.SREF, 0) + rec(amc.SNAME, 6, name.encode())
    if reflect or angle:
        body += rec(amc.STRANS, 1, struct.pack(">H", 0x8000 if reflect else 0))
    if angle:
        body += rec(amc.ANGLE, 5, real8(angle))
    return body + rec(amc.XY, 3, struct.pack(">2i", x, y)) + rec(amc.ENDEL, 0)


def structure(name, *elements):
    return (rec(amc.BGNSTR, 2, bytes(24)) + rec(amc.STRNAME, 6, name.encode())
            + b"".join(elements) + rec(amc.ENDSTR, 0))


def library(*structures):
    return (rec(amc.HEADER, 2, struct.pack(">h", 600)) + rec(amc.BGNLIB, 2, bytes(24))
            + rec(amc.LIBNAME, 6, b"LIB") + rec(amc.UNITS, 5, real8(1e-3) + real8(1e-9))
            + b"".join(structures) + rec(amc.ENDLIB, 0))


SQUARE = [(0, 0), (0, 500), (500, 500), (500, 0), (0, 0)]
# Macro 2 x 1 um with a leaf cell; drawn shape pokes 100 nm past the LEF box.
LEAF = structure("LEAF", boundary(1, SQUARE))
MACRO = structure("MACRO", sref("LEAF", 0, 0), sref("LEAF", 1500, 500),
                  boundary(2, [(-100, 0), (-100, 1000), (2000, 1000), (2000, 0), (-100, 0)]))
PDK = library(LEAF, MACRO)
PLACED = [("u0", 10000, 20000, "N"), ("u1", 10000, 5000, "FS")]
ACTUAL = library(LEAF, MACRO, structure(
    "TOP", sref("MACRO", 10000, 20000), sref("MACRO", 10000, 6000, reflect=True),
    boundary(3, [(0, 0), (0, 100), (100, 100), (100, 0), (0, 0)])))
LEF = "MACRO MACRO\n  CLASS BLOCK ;\n  ORIGIN 0 0 ;\n  SIZE 2 BY 1 ;\nEND MACRO\n"
DEF = ("UNITS DISTANCE MICRONS 1000 ;\nCOMPONENTS 2 ;\n" + "".join(
    f"    - {n} MACRO + FIXED ( {x} {y} ) {o} ;\n" for n, x, y, o in PLACED) + "END COMPONENTS\n")


def report(cell, markers):
    lines, dashes, by_rule = [cell, "-" * 40], "-" * 40, {}
    for rule, rect in markers:
        by_rule.setdefault(rule, []).append(rect)
    for rule, rects in by_rule.items():
        lines += [rule, dashes]
        lines += [" " + " ".join(f"{v:.3f}um" for v in rect) for rect in rects]
        lines.append(dashes)
    lines += [f"[INFO] COUNT: {len(markers)}", "[INFO] Should be divided by 3 or 4", ""]
    return "\n".join(lines) + "\n"


class Files(unittest.TestCase):
    def setUp(self):
        self.dir = tempfile.TemporaryDirectory()
        self.path = Path(self.dir.name)
        for name, data in (("pdk.gds", PDK), ("actual.gds", ACTUAL)):
            (self.path / name).write_bytes(data)
        (self.path / "m.lef").write_text(LEF)
        (self.path / "a.def").write_text(DEF)

    def tearDown(self):
        self.dir.cleanup()

    def run_tool(self, *argv):
        out = self.path / "out.json"
        code = amc.main([*argv, "--json", str(out)])
        return code, json.loads(out.read_text())


class Gds(Files):
    def test_real8_and_units(self):
        lib = amc.Library(ACTUAL)
        self.assertEqual(lib.units, (1e-3, 1e-9))
        self.assertEqual(amc.real8(real8(90.0)), 90.0)
        self.assertEqual(lib.tops(), ["TOP"])
        self.assertEqual(lib.reachable("MACRO"), {"MACRO", "LEAF"})

    def test_placements_match_def(self):
        code, report = self.run_tool("placements", "--gds", str(self.path / "actual.gds"), "--cell", "MACRO",
                                     "--lef", str(self.path / "m.lef"), "--def", str(self.path / "a.def"))
        self.assertEqual(code, 0)
        self.assertEqual(report["def_checks"][0]["problems"], [])
        by_name = {i["name"]: i for i in report["instances"]}
        self.assertEqual(by_name["u0"]["outline_um"], [10.0, 20.0, 12.0, 21.0])
        self.assertEqual(by_name["u1"]["outline_um"], [10.0, 5.0, 12.0, 6.0])
        self.assertTrue(by_name["u1"]["reflect"])

    def test_wrong_orientation_is_a_problem(self):
        (self.path / "a.def").write_text(DEF.replace(") FS", ") N"))
        code, report = self.run_tool("placements", "--gds", str(self.path / "actual.gds"), "--cell", "MACRO",
                                     "--lef", str(self.path / "m.lef"), "--def", str(self.path / "a.def"))
        self.assertEqual(code, 1)
        self.assertEqual(len(report["def_checks"][0]["problems"]), 2)

    def test_reference_keeps_pdk_bytes_and_srefs(self):
        out = self.path / "ref.gds"
        code, report = self.run_tool(
            "reference", "--gds", str(self.path / "actual.gds"), "--cell", "MACRO",
            "--lef", str(self.path / "m.lef"), "--def", str(self.path / "a.def"),
            "--pdk-gds", str(self.path / "pdk.gds"), "--out", str(out), "--expect", "2")
        self.assertEqual(code, 0)
        data = out.read_bytes()
        self.assertEqual(data[:len(PDK) - 4], PDK[:-4])
        ref = amc.Library(data)
        self.assertEqual(ref.tops(), ["TOP"])
        # Only the two SRAM SREFs: the top-level shape of the actual layout is gone.
        self.assertEqual([r[0][0] for _, r in ref.structures["TOP"]], [amc.SREF, amc.SREF])
        actual = amc.Library(ACTUAL)
        self.assertEqual([raw for raw, _ in ref.structures["TOP"]],
                         [raw for raw, r in actual.structures["TOP"] if r[0][0] == amc.SREF])
        self.assertEqual(report["drawn_bbox_um"], [-0.1, 0.0, 2.0, 1.0])
        self.assertFalse(report["drawn_within_lef"])

    def test_context_copies_only_nearby_top_shapes(self):
        argv = ["reference", "--gds", str(self.path / "actual.gds"), "--cell", "MACRO",
                "--lef", str(self.path / "m.lef"), "--pdk-gds", str(self.path / "pdk.gds"),
                "--out", str(self.path / "ref.gds")]
        # The layer 3 square at the origin is 10 um left of the macros.
        _, near = self.run_tool(*argv, "--context-halo", "1")
        self.assertEqual(near["context"]["shapes"], 0)
        _, far = self.run_tool(*argv, "--context-halo", "10")
        self.assertEqual((far["context"]["shapes"], far["context"]["by_layer"]), (1, {"3/0": 1}))
        top = amc.Library((self.path / "ref.gds").read_bytes()).structures["TOP"]
        self.assertEqual([r[0][0] for _, r in top], [amc.SREF, amc.SREF, amc.BOUNDARY])

    def test_reference_rejects_wrong_count(self):
        with self.assertRaises(SystemExit):
            amc.main(["reference", "--gds", str(self.path / "actual.gds"), "--cell", "MACRO",
                      "--lef", str(self.path / "m.lef"), "--pdk-gds", str(self.path / "pdk.gds"),
                      "--out", str(self.path / "ref.gds"), "--expect", "6"])

    def test_geometry_ignores_point_order_only(self):
        rotated = [(500, 500), (500, 0), (0, 0), (0, 500), (500, 500)][::-1]
        same = library(structure("LEAF", boundary(1, rotated)), MACRO)
        (self.path / "actual.gds").write_bytes(same)
        code, report = self.run_tool("geometry", "--actual-gds", str(self.path / "actual.gds"),
                                     "--pdk-gds", str(self.path / "pdk.gds"), "--cell", "MACRO")
        self.assertEqual((code, report["identical"]), (0, True))
        moved = library(structure("LEAF", boundary(1, [(0, 0), (0, 500), (505, 500), (505, 0)])), MACRO)
        (self.path / "actual.gds").write_bytes(moved)
        code, report = self.run_tool("geometry", "--actual-gds", str(self.path / "actual.gds"),
                                     "--pdk-gds", str(self.path / "pdk.gds"), "--cell", "MACRO")
        self.assertEqual((code, list(report["differing_cells"])), (1, ["LEAF"]))

    def test_transform_round_trip(self):
        for reflect in (False, True):
            for angle in (0, 90, 180, 270):
                trans = dict(xy=[7, -3], reflect=reflect, angle=angle, mag=1.0)
                self.assertEqual(amc.invert_point(trans, *amc.apply(trans, 5, 11)), (5, 11))


class Compare(Files):
    def setUp(self):
        super().setUp()
        amc.main(["reference", "--gds", str(self.path / "actual.gds"), "--cell", "MACRO",
                  "--lef", str(self.path / "m.lef"), "--pdk-gds", str(self.path / "pdk.gds"),
                  "--out", str(self.path / "ref.gds"), "--json", str(self.path / "placed.json")])

    def compare(self, actual, reference, *extra):
        (self.path / "a.rpt").write_text(report("TOP", actual))
        (self.path / "r.rpt").write_text(report("TOP", reference))
        return self.run_tool("compare", "--actual", str(self.path / "a.rpt"),
                             "--reference", str(self.path / "r.rpt"),
                             "--placements", str(self.path / "placed.json"), *extra)

    def test_identical_reports_pass(self):
        markers = [("Rule A", (10.1, 20.1, 10.2, 20.2)), ("Rule B", (10.5, 5.5, 11.0, 5.9))]
        code, result = self.compare(markers, markers)
        self.assertEqual((code, result["identical"], result["new"]["total"]), (0, 2, 0))

    def test_refragmented_new_and_missing(self):
        reference = [("Rule A", (10.0, 20.0, 10.4, 20.2)), ("Rule A", (11.0, 20.0, 11.2, 20.2))]
        actual = [("Rule A", (10.0, 20.0, 10.2, 20.2)), ("Rule A", (10.2, 20.0, 10.4, 20.2)),
                  ("Rule A", (11.0, 20.5, 11.2, 20.7)),      # inside the macro, not in reference
                  ("Rule B", (9.95, 20.1, 9.98, 20.2)),      # beyond LEF, within drawn extent
                  ("Rule C", (9.8, 20.1, 10.05, 20.2)),      # straddles the macro edge
                  ("Rule D", (30.0, 30.0, 30.1, 30.1))]      # top level
        code, result = self.compare(actual, reference)
        self.assertEqual(code, 1)
        self.assertEqual(result["actual_refragmented"]["total"], 2)
        self.assertEqual(result["reference_refragmented"]["total"], 1)
        self.assertEqual(result["new"]["total"], 4)
        self.assertEqual(result["new_by_region"], {"inside": 1, "edge": 1, "straddles": 1, "outside": 1})
        self.assertEqual(result["top_level_uncovered"], 2)
        self.assertEqual(result["missing"]["total"], 1)

    def test_missing_only_with_superset_reference(self):
        reference = [("Rule A", (10.0, 20.0, 10.4, 20.2)), ("Rule A", (11.0, 5.0, 11.2, 5.2))]
        code, result = self.compare(reference[:1], reference, "--allow-missing")
        self.assertEqual((code, result["missing"]["total"], result["new"]["total"]), (0, 1, 0))
        code, _ = self.compare(reference[:1], reference)
        self.assertEqual(code, 1)

    def test_duplicate_markers_count(self):
        marker = ("Rule A", (10.0, 20.0, 10.4, 20.2))
        code, result = self.compare([marker, marker], [marker])
        self.assertEqual((code, result["identical"], result["new"]["total"]), (1, 1, 1))

    def test_instances_compared_in_cell_coordinates(self):
        # The same cell-local marker in both instances, mirrored by the FS placement.
        reference = [("Rule A", (10.1, 20.1, 10.3, 20.4)), ("Rule A", (10.1, 5.6, 10.3, 5.9))]
        _, result = self.compare(reference, reference)
        self.assertTrue(all(i["same_as_first"] for i in result["reference_instances"].values()))

    def test_report_count_must_match(self):
        (self.path / "a.rpt").write_text(report("TOP", [("Rule A", (1, 1, 2, 2))]).replace("COUNT: 1", "COUNT: 2"))
        with self.assertRaises(ValueError):
            amc.parse_report(self.path / "a.rpt")


class Ranges(unittest.TestCase):
    def test_union_area_and_cover(self):
        self.assertEqual(amc.union_area([(0, 0, 2, 2), (1, 1, 3, 3)]), 7)
        index = amc.Index(Counter({("r", (0, 0, 5, 10)): 1, ("r", (5, 0, 10, 10)): 1}))
        self.assertTrue(amc.covered("r", (2, 2, 8, 8), index))
        self.assertFalse(amc.covered("r", (2, 2, 11, 8), index))
        self.assertFalse(amc.covered("other", (2, 2, 8, 8), index))


if __name__ == "__main__":
    unittest.main()
