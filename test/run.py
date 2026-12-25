"""Native Windows and POSIX entry point for the locked development tools."""
import argparse
import os
from pathlib import Path
import re
import subprocess
import sys

from cocotb_tools.check_results import get_results
from cocotb_tools.runner import get_runner

ROOT = Path(__file__).resolve().parents[1]
BUILD = ROOT / "sim_build"
# Each target supplies its own test modules and RTL source list.
MODULE_TARGETS = tuple(sorted(p.stem for p in (ROOT / "test/targets").glob("*.py")
                             if not p.stem.startswith("_")))

def simulate(sources, name, modules=None, env=None, *, top="tb", defines=None, waves=True, cases=None):
    from tools.audit_ihp import expected_cases, passed_cases
    if not modules:
        raise ValueError("No test modules selected")
    runner = get_runner("icarus")
    files = sources
    runner.build(sources=files, hdl_toplevel=top, defines=defines or {},
                 build_dir=BUILD / name, always=True, waves=waves,
                 build_args=["-Wall", "-Wno-timescale"], timescale=("1ns", "1ps"))
    selection = None
    if cases:
        selection = "^(" + "|".join(re.escape(f"{m}.{t}") for m, t in sorted(cases)) + ")$"
    result = runner.test(hdl_toplevel=top, test_filter=selection,
                         test_module=modules,
                         waves=waves, extra_env=env or {})
    total, failed = get_results(result)
    if not total or failed:
        raise SystemExit(f"{name}: {failed} failures in {total} tests")
    if cases or not os.environ.get("COCOTB_TEST_FILTER"):
        expected = cases or expected_cases(ROOT / "test", modules)
        if passed_cases(result) != expected:
            raise SystemExit(f"{name}: missing or skipped tests, expected {len(expected)}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('target', nargs='?', default='agg', choices=MODULE_TARGETS)
    parser.add_argument('--sram', type=Path, help='CMOS5L PDK path for store')
    args = parser.parse_args()
    if args.sram and args.target != 'store':
        parser.error('--sram requires store')
    target = args.target
    if not __debug__:
        raise SystemExit("Checks require Python assertions. Unset PYTHONOPTIMIZE.")
    os.chdir(ROOT)
    sys.path.insert(0, str(ROOT))  # expose programs.py to the simulator
    BUILD.mkdir(exist_ok=True)
    for key in ("TMP", "TEMP", "TMPDIR"):
        os.environ[key] = str(BUILD)
    os.environ.setdefault("YOWASP_CACHE_DIR", str(BUILD / "yowasp"))

    if target in MODULE_TARGETS:
        import importlib.util
        spec = importlib.util.spec_from_file_location(target, ROOT / f"test/targets/{target}.py")
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        options = {"sram": args.sram} if args.sram else {}
        module.run(simulate, [], BUILD, subprocess, **options)
    print(f"PASS ({target})")


if __name__ == "__main__":
    main()
