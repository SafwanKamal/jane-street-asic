"""Test target `agg_link_compare`: agg_link against the sequencers it replaces.

1. Lockstep: agg_link and the agg_spi/agg_i2c pair see the same random traffic
   and every output is compared on every clock.
2. The unchanged legacy pin-level tests run on agg_link through thin shells.
3. Negative controls: each breaks one rule in a scratch copy of agg_link and
   must be caught by the lockstep run of the named mode.
"""
from concurrent.futures import ThreadPoolExecutor
import os
import re
import shutil

TB = "test/agg_link_compare_tb.v"
LINK = "src/agg_link.v"
LEGACY = ["src/agg_spi.v", "src/agg_i2c.v"]
MODES = ("SPI controller", "SPI target", "I2C controller", "I2C target")
SEEDS = range(1, 5)
CYCLES = 400000
# Outcomes each mode must reach, so a lockstep pass cannot be vacuous.
CODES = ({0, 1, 4}, {0, 1, 2, 3}, {0, 1, 2, 3, 4}, {0, 3, 4})

# name: (original text in src/agg_link.v, replacement, mode that must catch it)
MUTANTS = {
    "spi-sample-late": ("cnt[7:0] == 8'd3", "cnt[7:0] == 8'd4", 0),
    "spi-first-edge-sample": ("phase && !first &&", "phase &&", 0),
    "spi-min-rate": ("rate < 8'd5", "rate < 8'd4", 0),
    "spi-wide-count": ("wide ? 5'd8 : 5'd16", "5'd16", 0),
    "spi-period": ("{7'd0, enable && !i2c && (start || !idle)}", "8'd0", 0),
    "spi-stale-store": ("(!i2c && idle) || (profile && shift_out", "(profile && shift_out", 0),
    "spi-stale-cursor": ("seize || advance || (finish && !i2c)", "seize || advance", 0),
    "spi-lost-high-byte": ("(target && cs_i && !more_rx)", "(target && cs_i)", 1),
    "spi-no-overrun": ("own ? E_LONG : at_end", "at_end", 1),
    "spi-joins-mid-frame": ("flag     <= !rst_n || cs_i;", "flag     <= 1'b1;", 1),
    "i2c-live-timer-step": ("(state[2] && at_high)", "1'b0", 2),
    "i2c-no-arbitration": ("differs && transmitting;", "1'b0;", 2),
    "i2c-read-length": ("(native_tw && rd) ? rlen", "(native_tw && rd) ? wlen", 2),
    "i2c-ack-last-byte": ("target || !at_end || (framed", "target || 1'b1 || (framed", 2),
    "i2c-no-timeout": ("cnt[20] && cnt[18]", "1'b0", 2),
    "i2c-any-address": ("if (differs && target && first && !last) rd <= 1'b0;", "", 3),
    "i2c-cut-byte-pointer": ("if (counted || cut)", "if (counted)", 3),
    "i2c-pointer-stored": ("(first || (target && flag))", "first", 3),
    "i2c-nack-ignored": ("own) && nack)", "own) && 1'b0)", 3),
}


def tool(name):
    path = shutil.which(name)
    if path:
        return path
    raise SystemExit(f"{name} is not on PATH")


def compile_bench(subprocess, link, output):
    subprocess.run([tool("iverilog"), "-g2005", "-Wall", "-Wno-timescale", "-s",
                    "agg_link_compare_tb", "-o", str(output), TB, str(link), *LEGACY],
                   check=True)


def lockstep(subprocess, image, mode, seed, cycles=CYCLES):
    result = subprocess.run([tool("vvp"), "-n", str(image), f"+mode={mode}", f"+seed={seed}",
                             f"+cycles={cycles}"], capture_output=True, text=True, timeout=600)
    passed = result.returncode == 0 and "PASS cycles=" in result.stdout
    # Only an actual mismatch counts as a catch, not a crash or a missing file.
    if not passed and "FAIL " not in result.stdout:
        raise SystemExit(f"mode {mode} seed {seed}: no verdict\n{result.stdout}{result.stderr}")
    return passed, result.stdout


def run_mutant(BUILD, subprocess, name):
    old, new, mode = MUTANTS[name]
    source = (BUILD.parent / LINK).read_text()
    if source.count(old) != 1:
        raise SystemExit(f"mutant {name}: text occurred {source.count(old)} times, expected 1")
    folder = BUILD / f"link-mut-{name}"
    folder.mkdir(parents=True, exist_ok=True)
    (folder / "agg_link.v").write_text(source.replace(old, new))
    compile_bench(subprocess, folder / "agg_link.v", folder / "bench.vvp")
    for seed in SEEDS:
        if not lockstep(subprocess, folder / "bench.vvp", mode, seed)[0]:
            return f"caught {name} in {MODES[mode]} lockstep, seed {seed}"
    raise SystemExit(f"mutant {name}: {MODES[mode]} lockstep did not notice it")


def run(simulate, RTL, BUILD, subprocess):
    compare(simulate, BUILD, subprocess, MUTANTS)


def compare(simulate, BUILD, subprocess, mutation_names):
    from tools.audit_ihp import expected_cases
    folder = BUILD / "link-lockstep"
    folder.mkdir(parents=True, exist_ok=True)
    image = folder / "bench.vvp"
    compile_bench(subprocess, LINK, image)
    with ThreadPoolExecutor(min(16, max(1, (os.cpu_count() or 1) - 2))) as pool:
        legacy = []
        for core in ("spi", "i2c"):
            module = f"test_agg_{core}"
            for case in sorted(expected_cases(BUILD.parent / "test", [module])):
                legacy.append(pool.submit(
                    simulate, [LINK, TB, f"test/agg_{core}_tb.v"], f"link-{core}-{case[1]}",
                    [module], top=f"agg_{core}_tb", waves=False, cases={case},
                    defines={"AGG_LINK_ADAPTER": 1}))
        runs = {(mode, seed): pool.submit(lockstep, subprocess, image, mode, seed)
                for mode in range(4) for seed in SEEDS}
        mutants = [pool.submit(run_mutant, BUILD, subprocess, name) for name in mutation_names]
        for mode, name in enumerate(MODES):
            ends, cycles, received = {}, 0, 0
            for seed in SEEDS:
                passed, text = runs[mode, seed].result()
                if not passed:
                    raise SystemExit(f"{name} seed {seed}:\n{text}")
                for code, count in re.findall(r"^ENDS .*error=(\d+) count=(\d+)", text, re.M):
                    ends[int(code)] = ends.get(int(code), 0) + int(count)
                done = re.search(r"PASS cycles=(\d+) bytes=(\d+)", text)
                cycles += int(done[1])
                received += int(done[2])
            if set(ends) != CODES[mode]:
                raise SystemExit(f"{name}: reached codes {sorted(ends)}, expected {sorted(CODES[mode])}")
            print(f"{name}: {cycles} equal clocks, {received} bytes, "
                  f"completions by code {dict(sorted(ends.items()))}")
        for test in legacy:
            test.result()
        print(f"{len(legacy)} legacy pin-level tests pass on agg_link")
        for mutant in mutants:
            print(mutant.result())
