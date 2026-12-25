"""Test target `agg_i2c`: the I2C engine against independent bus peers.

Besides the clean run, each negative control breaks one rule in a scratch copy
of the RTL and must make its named test fail.
"""
from concurrent.futures import ThreadPoolExecutor
import os
import re

from cocotb_tools.check_results import get_results
from cocotb_tools.runner import get_runner

BENCH = "test/agg_i2c_tb.v"
# name: (original text, replacement, test that must catch it)
MUTANTS = {
    "nack-ignored": ("else if (tx && sh[0])", "else if (1'b0)", "controller_nacks"),
    "nack-code": ("first ? E_ADDR : E_DATA", "E_ADDR", "controller_nacks"),
    "short-low": ("8'd60 : 8'd242", "8'd50 : 8'd242", "controller_transfers"),
    "ack-last-read": ("(target || n != rlen)", "1'b1", "controller_transfers"),
    "stop-instead-of-restart": ("(rlen != 5'd0) ? FREE : STOP", "STOP", "controller_transfers"),
    "no-stretch-wait": ("wire at_high   = scl && scl_q && cnt", "wire at_high   = cnt", "controller_stretch"),
    "stale-count": ("wire at_low    = !scl && !scl_q", "wire at_low    = !scl", "controller_spikes"),
    "short-timeout": ("cnt[20] && cnt[18]", "cnt[20]", "controller_timeout"),
    "no-readback": ("sh[7] != sda) finish", "1'b0) finish", "controller_bus_faults"),
    "eight-clocks": ("else if (bitn[3]) finish", "else if (bitn == 4'd7) finish", "controller_recovery"),
    "no-scl-filter": ("&& &scl_n)", ")", "controller_spikes"),
    "sda-not-delayed": ("&& &sda_n)", "&& &sda_n[1:0])", "target_register_file"),
    "no-pointer": ("n    <= {1'b0, sh[3:0]}", "n    <= 5'd0", "target_register_file"),
    "loose-address": ("sh[7:1] == address", "sh[7:2] == address[6:1]", "target_ignores_others"),
    "break-unreported": ("mid_byte ? E_BUS : 3'd0", "3'd0", "target_probe_and_breaks"),
    "idle-timeout": ("timed_out && !scl_q && (", "timed_out && !scl && (", "target_timeout_and_abort"),
}


def run_mutant(BUILD, name):
    old, new, case = MUTANTS[name]
    source = (BUILD.parent / "src/agg_i2c.v").read_text()
    if source.count(old) != 1:
        raise SystemExit(f"mutant {name}: text must occur once")
    folder = BUILD / f"i2c-mut-{name}"
    folder.mkdir(parents=True, exist_ok=True)
    (folder / "agg_i2c.v").write_text(source.replace(old, new))
    runner = get_runner("icarus")
    runner.build(sources=[folder / "agg_i2c.v", BENCH], hdl_toplevel="agg_i2c_tb",
                 build_dir=folder, always=True, build_args=["-Wno-timescale"],
                 timescale=("1ns", "1ps"), log_file=folder / "build.log")
    results = runner.test(hdl_toplevel="agg_i2c_tb", test_module=["test_agg_i2c"],
                          test_filter=f"^{re.escape('test_agg_i2c.' + case)}$",
                          log_file=folder / "test.log")
    if get_results(results) != (1, 1):
        raise SystemExit(f"mutant {name}: {case} did not fail")
    return f"caught {name} by {case}"


def run(simulate, RTL, BUILD, subprocess):
    from tools.audit_ihp import expected_cases
    # Each test gets its own simulator, so slow timeout tests overlap the rest.
    cases = sorted(expected_cases(BUILD.parent / "test", ["test_agg_i2c"]))
    with ThreadPoolExecutor(min(8, os.cpu_count() or 1)) as pool:
        clean = [pool.submit(simulate, ["src/agg_i2c.v", BENCH], f"i2c-{case[1]}",
                             ["test_agg_i2c"], top="agg_i2c_tb", waves=False, cases={case})
                 for case in cases]
        mutants = [pool.submit(run_mutant, BUILD, name) for name in MUTANTS]
        for test in clean:
            test.result()
        for mutant in mutants:
            print(mutant.result())
