"""Run test/test_agg.py on a mapped aggregator netlist with the IHP functional models.

By default this replays all ten aggregator scenarios against
tt_um_safwankamal_agg at the silicon
host divider (DIV=50), one simulator process per test, in a fresh scratch
directory. Nothing inside the build is written. Run it in WSL with the
gate-level environment that tools/ihp.sh setup creates:

    ~/jane-street-asic/gl/bin/python tools/agg_gates.py ~/jane-street-asic/agg8
    ~/jane-street-asic/gl/bin/python tools/agg_gates.py ~/jane-street-asic/agg8 --tests register_map_no_overlap

Exit status is zero only if every selected test ran and passed with no skips.
"""
import argparse
import json
import multiprocessing
from hashlib import file_digest
import os
from pathlib import Path
import re
import shutil
import sys
import tempfile
import time

ROOT = Path(__file__).resolve().parents[1]
TOP = "tt_um_safwankamal_agg"
MODULE = "test_agg"
SRAM = "RM_IHPSG13_1P_256x16_c2_bm_bist"
RTL = ("agg_top.v", "agg_mac.v", "agg_link.v", "agg_steps.v", "agg_transaction.v", "port_ctl.v", "wire_engine.v", "port_store.v",
       "dispatch.v", "host_port.v", "port_pins.v", "wide_out.v")


def digest(path):
    with open(path, "rb") as stream:
        return file_digest(stream, "sha256").hexdigest()


def check_netlist(netlist):
    """Accept only a flat mapped top whose macros all have models here."""
    text = netlist.read_text()
    modules = re.findall(r"(?m)^\s*module\s+(\w+)", text)
    if modules != [TOP]:
        raise SystemExit(f"{netlist}: expected only module {TOP}, found {modules}")
    macros = set(re.findall(r"\bRM_IHPSG13_\w+", text))
    if macros != {SRAM}:
        raise SystemExit(f"{netlist}: expected {SRAM} macros only, found {sorted(macros) or 'none'}")
    cells = len(re.findall(r"(?m)^\s*sg13cmos5l_\w+\s", text))
    srams = len(re.findall(rf"(?m)^\s*{SRAM}\s", text))
    if not cells or srams != 6:
        raise SystemExit(f"{netlist}: expected standard cells and six SRAMs, got {cells} and {srams}")
    return cells, srams


def models(pdk_root):
    ref = pdk_root / "ihp-sg13cmos5l/libs.ref"
    files = [ref / "sg13cmos5l_io/verilog/sg13cmos5l_io.v",
             ref / "sg13cmos5l_stdcell/verilog/sg13cmos5l_udp.v",
             ref / "sg13cmos5l_stdcell/verilog/sg13cmos5l_stdcell.v",
             ref / "sg13cmos5l_sram/verilog/RM_IHPSG13_1P_core_behavioral_bm_bist.v",
             ref / f"sg13cmos5l_sram/verilog/{SRAM}.v"]
    if missing := [str(f) for f in files if not f.is_file()]:
        raise SystemExit("Missing PDK models: " + ", ".join(missing))
    return files


def source_note(build):
    """Report whether the build's frozen RTL still matches this checkout."""
    changed = []
    for name in RTL:
        frozen = build / "src" / name
        if not frozen.is_file():
            return None
        # ihp.sh prepends one `define line per feature flag.
        lines = frozen.read_text().splitlines(True)
        while lines and lines[0].startswith("`define FABRIC_"):
            lines.pop(0)
        if "".join(lines) != (ROOT / "src" / name).read_text():
            changed.append(name)
    return changed


def init_worker(runner, out, env, module):
    global simulation
    simulation = runner, out, env, module


def run_case(name):
    import resource
    from cocotb_tools.check_results import get_results
    from audit_ihp import passed_cases

    runner, out, env, module = simulation
    capture = out / f'{name}.capture.json'
    if module != MODULE:
        env = dict(env, AGG_CAPTURE=str(capture))
    start = time.monotonic()
    xml = out / f"{name}.xml"
    try:
        runner.test(test_module=module, hdl_toplevel=TOP, test_dir=out / name,
                    test_filter=f"^{module}\\.{name}$", extra_env=env, waves=False,
                    results_xml=str(xml), log_file=out / f"{name}.log")
        total, failed = get_results(xml)
        ok = total == 1 and not failed and passed_cases(xml) == {(module, name)}
        if ok and module != MODULE:
            ok = bool(json.loads(capture.read_text()))
    except (SystemExit, Exception) as error:
        print(f"{name}: {error!r}", flush=True)
        ok = False
    peak = resource.getrusage(resource.RUSAGE_CHILDREN).ru_maxrss // 1024
    row = f"{name:32s} {'PASS' if ok else 'FAIL'} {time.monotonic() - start:8.0f} s  peak {peak} MB"
    print(row, flush=True)
    return name, ok, row


def main():
    from cocotb_tools.runner import get_runner
    sys.path[:0] = [str(ROOT / "tools")]
    from audit_ihp import expected_cases

    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("build", type=Path, help="IHP build directory with runs/wokwi/final/nl")
    parser.add_argument("--netlist", type=Path, help="netlist to use instead of the build's final one")
    parser.add_argument('--trial', choices=('heldout', 'change', 'pressure', 'paced', 'transaction', 'ls_token', 'steps', 'humidity', 'phases', 'framed_phases', 'mac', 'mac_bridge', 'event_profiles', 'event_packet', 'event_abort', 'event_i2c', 'events', 'mixed_wire', 'mixed', 'mixed_reverse', 'stop_rx'),
                        help='extra qualification on this revision, separate from the 10 standard tests')
    parser.add_argument('--trial-sha256', help='required SHA-256 of the selected mapped netlist for --trial')
    parser.add_argument('--policy', type=int, choices=(0, 1, 2),
                        help='run the pressure case with just DRR, urgency or AUTO, respectively')
    parser.add_argument("--tests", help="comma-separated subset of test names (focused run)")
    parser.add_argument("--div", type=int, default=50, help="host UART divider compiled into the netlist")
    parser.add_argument("--base", type=Path, default=Path(os.environ.get("IHP_HOME", Path.home() / "jane-street-asic")),
                        help="IHP_HOME with gl, icarus13 and pdk")
    parser.add_argument("--out", type=Path, help="new scratch directory (default: BASE/agg-gates-NAME.XXXXXX)")
    parser.add_argument('--jobs', type=int, default=1, help='concurrent isolated simulations on Linux')
    args = parser.parse_args()
    if args.jobs < 1:
        parser.error('--jobs must be positive')
    if args.policy is not None and args.trial != 'pressure':
        parser.error('--policy requires --trial pressure')
    if not __debug__:
        raise SystemExit("Checks require Python assertions. Unset PYTHONOPTIMIZE.")

    build = args.build.resolve()
    netlist = (args.netlist or build / f"runs/wokwi/final/nl/{TOP}.nl.v").resolve()
    if not netlist.is_file():
        raise SystemExit(f"No netlist at {netlist}")
    cells, srams = check_netlist(netlist)
    files = models(args.base / "pdk")
    icarus = args.base / "icarus13/usr/bin"
    if not (icarus / "iverilog").is_file():
        raise SystemExit(f"Missing Icarus 13 at {icarus}. Run tools/ihp.sh setup.")

    module = f'{MODULE}_{args.trial}' if args.trial else MODULE
    if args.trial:
        if digest(netlist) != args.trial_sha256 or args.div != 50 or source_note(build) != []:
            parser.error('Trials require matching frozen RTL, --trial-sha256 and DIV=50')
    elif args.trial_sha256:
        parser.error('--trial-sha256 requires --trial')
    expected = expected_cases(ROOT / 'test', [module])
    if not expected:
        parser.error(f'No tests found in {module}')
    if args.tests:
        selected = {(module, name) for name in args.tests.split(",")}
        if unknown := selected - expected:
            raise SystemExit(f"Unknown tests: {sorted(n for _, n in unknown)}")
    else:
        selected = expected
        if not args.trial and len(selected) != 10:
            raise SystemExit(f"Expected 10 aggregator tests, found {len(selected)}")

    if args.out:
        args.out.mkdir(parents=True)
        out = args.out.resolve()
    else:
        out = Path(tempfile.mkdtemp(prefix=f"agg-gates-{build.name}.", dir=args.base))
    # Copy so a concurrent rebuild cannot change the netlist under the run.
    shutil.copy2(netlist, out / "gate_level_netlist.v")
    rtl = build / "src/agg_top.v"
    if not rtl.is_file():
        rtl = ROOT / "src/agg_top.v"
    shutil.copy2(rtl, out / "agg_top.v")
    bench = out / f'{module}.py'
    shutil.copy2(ROOT / 'test' / bench.name, bench)
    sources = [*files, out / "gate_level_netlist.v"]
    support = []
    if args.trial:
        if digest(sources[-1]) != args.trial_sha256:
            raise SystemExit('Netlist changed while taking snapshot')
        helpers = ['test/test_agg.py', 'programs.py', 'examples/uart/receiver.py',
                   'live/__init__.py', 'live/agg_host.py', 'live/protocol.py', 'live/agg_receive.py']
        if args.trial in ('transaction', 'steps', 'humidity', 'phases', 'framed_phases'):
            helpers += ['live/transactions.py', 'tools/agg_pin_audit.py']
        if args.trial in ('steps', 'humidity'):
            helpers += ['test/test_agg_transaction.py', 'live/steps.py']
        if args.trial in ('phases','framed_phases'):
            helpers += ['test/test_agg_transaction.py', 'live/phases.py']
        if args.trial == 'mixed_reverse':
            helpers.append('test/test_agg_mixed.py')
        if args.trial == 'mixed_wire':
            helpers.append('test/test_agg_event_i2c.py')
        if args.trial in ('event_i2c','mixed_wire'):
            helpers.append('test/test_agg_event_profiles.py')
        if args.trial in ('event_profiles', 'event_packet', 'event_abort', 'event_i2c', 'events', 'mixed_wire'):
            helpers += ['test/test_agg_phases.py', 'live/phases.py', 'live/steps.py']
        if args.trial in ('mac_bridge', 'event_profiles', 'event_packet', 'event_abort', 'event_i2c', 'events', 'mixed_wire', 'mixed', 'mixed_reverse'):
            helpers += ['test/test_agg_mac.py', 'test/test_agg_transaction.py',
                        'live/transactions.py', 'tools/agg_pin_audit.py']
        if args.trial == 'paced':
            helpers.append('test/test_agg_pressure.py')
        if args.trial == 'heldout':
            helpers += ['test/agg_draw_pool.json', 'test/agg_draw_result.json', 'test/agg_observed.py']
        for source in helpers:
            dest = out / source.removeprefix('test/')
            dest.parent.mkdir(parents=True, exist_ok=True)
            shutil.copy2(ROOT / source, dest)
            support.append(dest)
    with open(out / "inputs.sha256", "w") as manifest:
        for path in [*sources, out / 'agg_top.v', bench, *support]:
            manifest.write(f"{digest(path)}  {path}\n")

    os.environ["PATH"] = f"{icarus}:{os.environ['PATH']}"
    for key in ("COCOTB_TEST_FILTER", "COCOTB_TESTCASE", "COCOTB_TEST_MODULES"):
        os.environ.pop(key, None)
    for key in ("TMP", "TEMP", "TMPDIR"):
        os.environ[key] = str(out)
    sys.path[:0] = [str(out), str(ROOT / "test"), str(ROOT)]
    os.nice(10)  # yield to any layout jobs sharing the machine
    print(f"netlist {netlist} ({cells} cells, {srams} SRAMs) sha256 {digest(netlist)}")
    changed = source_note(build)
    if changed is None:
        print("build has no frozen src/, register decode checked against this checkout")
    elif changed:
        print(f"NOTE: build RTL differs from this checkout in {', '.join(changed)}")
    else:
        print("build RTL matches this checkout")
    print(f"scratch {out}, DIV={args.div}, {len(selected)} tests")

    runner = get_runner("icarus")
    start = time.time()
    runner.build(sources=sources, hdl_toplevel=TOP, build_dir=out / "sim_build",
                 defines={"GL_TEST": 1, "FUNCTIONAL": 1, "SIM": 1}, always=True,
                 build_args=["-Wno-timescale"], timescale=("1ns", "1ps"),
                 log_file=out / "build.log")
    print(f"compiled in {time.time() - start:.0f} s", flush=True)

    env = {"AGG_HOST_DIV": str(args.div), "AGG_GATES": "1", "AGG_TOP_RTL": str(out / "agg_top.v")}
    if args.trial == 'pressure':
        env['AGG_POLICY'] = '0,1,2' if args.policy is None else str(args.policy)
        print(f"Pressure policy selection: {env['AGG_POLICY']}", flush=True)
    # Compile once, then use separate processes: the runner mutates its
    # environment, so parallel tests must not share a Python interpreter.
    longest = ('wide_allocator_comparison', 'auto_repeated_bursts', 'framed_loopback', 'three_to_three')
    names = sorted((name for _, name in selected), key=lambda n: (longest.index(n) if n in longest else len(longest), n))
    if args.jobs == 1:
        init_worker(runner, out, env, module)
        results = list(map(run_case, names))
    else:
        with multiprocessing.get_context('fork').Pool(min(args.jobs, len(names)), init_worker,
                                                      (runner, out, env, module)) as pool:
            results = pool.map(run_case, names, chunksize=1)
    passed = {(module, name) for name, ok, _ in results if ok}
    rows = [row for _, _, row in results]

    summary = f"TESTS={len(selected)} PASS={len(passed)} FAIL={len(selected) - len(passed)}"
    (out / "summary.txt").write_text("\n".join([str(netlist), digest(netlist), f"DIV={args.div}", *rows, summary, ""]))
    print(summary)
    if passed != selected:
        raise SystemExit(f"Gate regression failed, see {out}")
    print(f"PASS ({'all' if selected == expected else 'focused'} {module} gates)")


if __name__ == "__main__":
    main()
