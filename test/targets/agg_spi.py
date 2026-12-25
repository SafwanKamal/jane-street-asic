"""Test target `agg_spi`: the SPI controller/peripheral against independent peers.

Besides the clean run, each negative control breaks one rule in a scratch copy
of the RTL under sim_build/spi-mut-* and must make its named test fail.
"""
from concurrent.futures import ThreadPoolExecutor
import os
import re

from cocotb_tools.check_results import get_results
from cocotb_tools.runner import get_runner

BENCH = "test/agg_spi_tb.v"

# name: (original text in src/agg_spi.v, replacement, test that must catch it)
MUTANTS = {
    "no-zero-count-check": (
        "(count == 5'd0) ||",
        "1'b0 ||",
        "controller_invalid_and_abort",
    ),
    "no-wide-count-limit": (
        "(wide ? (count > 5'd8) : (count > 5'd16))",
        "(count > 5'd16)",
        "controller_invalid_and_abort",
    ),
    "no-min-rate-check": (
        "wire       invalid_rate  = half_period < MIN_HALF;",
        "wire       invalid_rate  = 1'b0;",
        "controller_invalid_and_abort",
    ),
    "wrong-sample-delay": (
        "else\n                            sample_cnt <= 2'd3;",
        "else\n                            sample_cnt <= 2'd1;",
        "controller_rates_and_sync",
    ),
    "wrong-cpol-idle": (
        "sck_o   <= cpol;",
        "sck_o   <= 1'b0;",
        "controller_modes_and_orders",
    ),
    "wrong-cpha-edge": (
        "wire t_sample_edge = cpha ? sck_trail : sck_lead;",
        "wire t_sample_edge = sck_lead;",
        "target_modes_orders_widths",
    ),
    "wrong-lsb-dir": (
        "wire [3:0] next_b        = lsb ? (b + 4'd1) : (b - 4'd1);",
        "wire [3:0] next_b        = b - 4'd1;",
        "controller_modes_and_orders",
    ),
    "swap-wide-endian": (
        "rx_index <= wide ? {word_idx[2:0], 1'b0} : word_idx[3:0];",
        "rx_index <= wide ? {word_idx[2:0], 1'b1} : word_idx[3:0];",
        "controller_word_widths",
    ),
    "dirty-rx-buf": (
        "rx_buf   <= 16'd0;\n                    word_idx <= word_idx + 5'd1;",
        "rx_buf   <= rx_next;\n                    word_idx <= word_idx + 5'd1;",
        "controller_word_widths",
    ),
    "no-cs-high-gap": (
        "state <= C_CS_HI;",
        "state <= IDLE; busy <= 1'b0; done <= 1'b1; error <= E_OK;",
        "controller_invalid_and_abort",
    ),
    "no-target-tristate": (
        "dout_oe <= !target;",
        "dout_oe <= 1'b1;",
        "target_modes_orders_widths",
    ),
    "no-short-error": (
        "word_idx != count ? E_SHORT : E_OK",
        "E_OK",
        "target_short_long_invalid_abort",
    ),
    "no-long-error": (
        "overlen ? E_LONG :",
        "1'b0 ? E_LONG :",
        "target_short_long_invalid_abort",
    ),
    "overlen-corrupts-rx": (
        "t_sample_edge && (word_idx != count)",
        "t_sample_edge",
        "target_short_long_invalid_abort",
    ),
    "join-mid-frame": (
        "wire cs_fall       = cs_q && !cs_i;",
        "wire cs_fall       = !cs_i;",
        "target_short_long_invalid_abort",
    ),
    "drop-tfin-flush": (
        "if (emit_hi) begin\n                            state <= T_FIN;",
        "if (1'b0) begin\n                            state <= T_FIN;",
        "target_short_long_invalid_abort",
    ),
}


def run_mutant(BUILD, name):
    old, new, case = MUTANTS[name]
    source = (BUILD.parent / "src/agg_spi.v").read_text()
    if source.count(old) != 1:
        raise SystemExit(f"mutant {name}: text occurred {source.count(old)} times, expected 1")
    folder = BUILD / f"spi-mut-{name}"
    folder.mkdir(parents=True, exist_ok=True)
    (folder / "agg_spi.v").write_text(source.replace(old, new))
    runner = get_runner("icarus")
    runner.build(sources=[folder / "agg_spi.v", BENCH], hdl_toplevel="agg_spi_tb",
                 build_dir=folder, always=True, build_args=["-Wno-timescale"],
                 timescale=("1ns", "1ps"), log_file=folder / "build.log")
    results = runner.test(hdl_toplevel="agg_spi_tb", test_module=["test_agg_spi"],
                          test_filter=f"^{re.escape('test_agg_spi.' + case)}$",
                          log_file=folder / "test.log")
    if get_results(results) != (1, 1):
        raise SystemExit(f"mutant {name}: {case} did not fail ({get_results(results)})")
    return f"caught {name} by {case}"


def run(simulate, RTL, BUILD, subprocess):
    from tools.audit_ihp import expected_cases
    cases = sorted(expected_cases(BUILD.parent / "test", ["test_agg_spi"]))
    with ThreadPoolExecutor(min(8, os.cpu_count() or 1)) as pool:
        clean = [pool.submit(simulate, ["src/agg_spi.v", BENCH], f"spi-{case[1]}",
                             ["test_agg_spi"], top="agg_spi_tb", waves=False, cases={case})
                 for case in cases]
        mutants = [pool.submit(run_mutant, BUILD, name) for name in MUTANTS]
        for test in clean:
            test.result()
        for mutant in mutants:
            print(mutant.result())
