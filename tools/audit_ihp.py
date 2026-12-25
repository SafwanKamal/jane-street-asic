"""Summarize one local IHP build. --strict requires all local signoff evidence."""
import argparse
import ast
from hashlib import file_digest
import json
from pathlib import Path
import re
import xml.etree.ElementTree as ET


PRECHECKS = {"KLayout pin label overlapping drawing", "KLayout SG13CMOS5L DRC",
             "KLayout zero area", "KLayout Checks", "Pin check", "Boundary check",
             "Layer check", "Cell name check", "Analog pin check", "Verilog syntax check"}


def digest(path):
    with path.open("rb") as stream:
        return file_digest(stream, "sha256").hexdigest()


def passed_cases(path):
    if not path.exists():
        return set()
    return passed_xml(ET.parse(path).getroot())


def passed_xml(root):
    for suite in root.iter("testsuite"):
        if any(int(suite.get(key, "0")) for key in ("errors", "failures", "skipped")):
            return set()
    if any(root.find(f".//{tag}") is not None for tag in ("error", "failure", "skipped")):
        return set()
    items = [(c.get("classname"), c.get("name")) for c in root.iter("testcase")]
    if len(items) != len(set(items)) or any(not name for _, name in items):
        return set()
    return set(items)


def expected_cases(test, modules=None):
    if modules is None:
        modules = re.search(r"(?m)^COCOTB_TEST_MODULES\s*=\s*(.+)$",
                            (test / "Makefile").read_text()).group(1).strip().split(",")
    cases = set()
    for module in modules:
        tree = ast.parse((test / f"{module}.py").read_text())
        for func in tree.body:
            if isinstance(func, ast.AsyncFunctionDef) and any(
                ast.unparse(d).startswith("cocotb.test(") for d in func.decorator_list
            ):
                cases.add((module, func.name))
    return cases


def aggregator_cases(build, results, expected, bench, pdk_root):
    """Require independently selected gate cases bound to this final netlist."""
    from agg_gates import models
    netlist = build / 'runs/wokwi/final/nl/tt_um_safwankamal_agg.nl.v'
    summary = results / 'summary.txt'
    copy = results / 'gate_level_netlist.v'
    if not all(p.is_file() for p in (netlist, summary, copy, results / 'inputs.sha256')):
        return set()
    lines = summary.read_text().splitlines()
    if len(expected) != 10 or len(lines) != 14 or lines[1:3] != [digest(netlist), 'DIV=50']:
        return set()
    if digest(copy) != lines[1] or lines[-1] != 'TESTS=10 PASS=10 FAIL=0':
        return set()
    if {tuple(row.split()[:2]) for row in lines[3:-1]} != {(name, 'PASS') for _, name in expected}:
        return set()
    manifest = (results / 'inputs.sha256').read_text().splitlines()
    inputs = {Path(path).name: value for value, path in (line.split('  ', 1) for line in manifest)}
    frozen_test = results / 'test_agg.py'
    rtl = results / 'agg_top.v'
    files = [copy, frozen_test, rtl, *models(pdk_root)]
    if len(manifest) != len(files) or any(not p.is_file() or inputs.get(p.name) != digest(p) for p in files):
        return set()
    if digest(frozen_test) != digest(bench) or digest(rtl) != digest(build / 'src/agg_top.v'):
        return set()
    if expected_cases(results, ['test_agg']) != expected:
        return set()
    return {(module, name) for module, name in expected
            if passed_cases(results / f'{name}.xml') == {(module, name)}}


def audit(build, agg_gates=None, agg_gate_test=None):
    run = build / "runs/wokwi"
    final = run / "final"
    problems = []
    resolved = json.loads((run / "resolved.json").read_text())
    top = resolved["DESIGN_NAME"]
    aggregator = top == "tt_um_safwankamal_agg"
    manifest = build / "inputs.sha256"
    if manifest.exists():
        hashes = {}
        for line in manifest.read_text().splitlines():
            value, name = line.split("  ", 1)
            hashes[name] = value
            if not (build / name).is_file() or digest(build / name) != value:
                problems.append(f"Input hash mismatch for {name}")
        required = {"src/wire_engine.v", "src/config.json", "info.yaml"}
        if aggregator:
            # The aggregator replaces project.v, including in frozen builds.
            required.update({"src/agg_top.v", "src/port_ctl.v", "src/port_store.v", "src/dispatch.v",
                             "src/host_port.v", "src/port_pins.v", "src/wide_out.v", "src/config_merged.json",
                             "sram.vh", "sram-power.lef", "competition_pdn.tcl", "odb_stripes.py",
                             "librelane_plugin_sram_pdn.py"})
            if resolved.get("SYNTH_ABC_STRATEGY_SCRIPT"):
                required.add(Path(resolved["SYNTH_ABC_STRATEGY_SCRIPT"]).name)
            if "AGG_LOCAL_SRAM" in (resolved.get("VERILOG_DEFINES") or []):
                required.add("agg_local_sram.tcl")
            if any(run.glob("*-project-aggdrivepostgrt")):
                required.update({"librelane_plugin_agg_drive.py", "agg_drive.tcl", "agg_repair.tcl"})
            if any(run.glob("*-project-repairresetpostgpl")):
                required.update({"agg_reset.tcl", "librelane_plugin_agg_reset.py"})
        else:
            required.add("src/project.v")
        if missing := required - hashes.keys():
            problems.append("Incomplete input manifest: " + ", ".join(sorted(missing)))
    else:
        problems.append("Missing input manifest")

    print(f"{build.name}   {resolved['PDK']}   {resolved['CLOCK_PERIOD']} ns")
    stat = next(run.glob("*-yosys-synthesis/reports/stat.rpt")).read_text()
    cells = re.search(r"(?m)^\s*(\d+)\s+\S+\s+cells$", stat).group(1)
    area = re.search(r"Chip area for module .*?:\s*([\d.]+)", stat).group(1)
    print(f"{int(cells):,} mapped cells   {float(area):,.0f} um^2 before routing")
    if (final / "metrics.json").exists():
        metrics = json.loads((final / "metrics.json").read_text())
    else:
        sta = next(run.glob("*-openroad-stapostpnr/state_out.json"))
        metrics = json.loads(sta.read_text())["metrics"]
        problems.append("Final reports pending, using post-route STA")
    if aggregator:
        if resolved['CLOCK_PERIOD'] != 20 or metrics.get('design__instance__count__macros') != 6:
            problems.append('Expected six SRAMs and the 20 ns aggregator clock')
        for corner in ('nom_slow_1p08V_125C', 'nom_typ_1p20V_25C', 'nom_fast_1p32V_m40C'):
            for check in ('setup', 'hold'):
                if not metrics.get(f'timing__{check}__ws__corner:{corner}', -1) >= 0:
                    problems.append(f'Missing or negative {check} slack at {corner}')
        if metrics.get('design__critical_disconnected_pin__count') != 0:
            problems.append('Missing or failing critical pin connectivity check')
    print(f"{metrics['design__instance__area__stdcell']:,.0f} um^2 after routing   "
          f"{metrics['design__instance__utilization']:.2%} utilization")
    for check in ("setup", "hold"):
        slack = metrics[f"timing__{check}__ws"]
        print(f"{check} slack {slack:+.4f} ns")
        if not slack >= 0:
            problems.append(f"Negative {check} slack")
    for key in ("timing__setup_vio__count", "timing__hold_vio__count",
                "design__max_fanout_violation__count", "design__max_slew_violation__count",
                "design__max_cap_violation__count", "route__drc_errors",
                "antenna__violating__nets", "antenna__violating__pins",
                "magic__drc_error__count", "design__lvs_error__count", "flow__errors__count"):
        if metrics.get(key) != 0:
            problems.append(f"{key} = {metrics.get(key, 'missing')}")
    power = next(run.glob("*-openroad-irdropreport/irdrop.rpt"), None)
    for net in ("VPWR", "VGND"):
        if not power or f"All shapes on net {net} are connected." not in power.read_text():
            problems.append(f"No connectivity pass for {net}")

    for source, dest in (("gds", "gds"), ("lef", "lef"), ("nl", "v")):
        original = final / source / f"{top}.{source}{'.v' if source == 'nl' else ''}"
        if not original.exists():
            problems.append(f"No final {source}")
            continue
        value = digest(original)
        print(f"{source} SHA-256 {value}")
        copies = [build / "layout" / f"{top}.{dest}"]
        if source == "nl" and not (aggregator and agg_gates):
            copies.append(build / "test/gate_level_netlist.v")
        for copy in copies:
            if not copy.is_file() or digest(copy) != value:
                problems.append(f"Missing or mismatched {copy.relative_to(build)}")

    precheck = passed_cases(build / "tt/precheck/reports/results.xml")
    expected = expected_cases(build / "test", ["test_agg"] if aggregator else None)
    if aggregator:
        bench = agg_gate_test or build / 'test/test_agg.py'
        if agg_gate_test:
            print(f'Explicit gate test revision: {bench} SHA-256 {digest(bench)}')
        gates = aggregator_cases(build, agg_gates or build / 'agg-gates', expected, bench,
                                 Path(resolved['PDK_ROOT']))
        if metrics.get('magic__illegal_overlap__count') != 0:
            problems.append('Missing or failing Magic illegal overlap check')
        drc = ET.parse(build / 'tt/precheck/reports/drc_sg13cmos5l.xml').getroot()
        if (drc.tag != 'report-database' or drc.findtext('top-cell') != top
                or drc.find('items') is None or drc.findall('.//item')
                or not {'Cnt.c', 'Cnt.c.digibnd', 'Cnt.c.SRAM'} <= {
                    item.text for item in drc.findall('.//category/name')}):
            problems.append('Expected empty full-main KLayout report including the SRAM contact rules')
    else:
        gates = passed_cases(build / "test/results.xml")
    print(f"{len(precheck)} prechecks   {len(gates & expected)}/{len(expected)} gate tests")
    if not PRECHECKS <= {name for _, name in precheck}:
        problems.append("No complete passing Tiny Tapeout precheck")
    if not expected or gates != expected:
        problems.append("No complete passing gate regression")
    return problems


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("build", type=Path)
    parser.add_argument("--strict", action="store_true")
    parser.add_argument("--agg-gates", type=Path, help="scratch output from tools/agg_gates.py")
    parser.add_argument('--agg-gate-test', type=Path,
                        help='explicit test_agg.py revision used to rerun all ten gate cases')
    args = parser.parse_args()
    if args.agg_gate_test and not args.agg_gates:
        parser.error('--agg-gate-test requires --agg-gates')
    try:
        issues = audit(args.build, args.agg_gates, args.agg_gate_test)
    except (StopIteration, OSError, AttributeError, KeyError, ValueError, ET.ParseError) as error:
        parser.error(f"Missing or unreadable snapshot data ({type(error).__name__} {error})")
    if not issues:
        print("Local checks passed")
    for issue in issues:
        print(f"- {issue}")
    if args.strict and issues:
        raise SystemExit(1)
