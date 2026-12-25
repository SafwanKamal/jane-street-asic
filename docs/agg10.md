# agg10: preserve byte alignment through queue saturation

`agg10a` and `agg10b` are separate builds from the frozen `agg9b` (`711ae1c`). No timing, GDS, precheck or gate-simulation result transfers between layouts. The four previously drawn protocol profiles are regression tests on this revision, **not** new blind trials.

## What changed

A UART sender cannot see the SRAM occupancy. On agg9b, the controller stopped a streaming receive program near full and restarted it when space returned. A low data bit could then be mistaken for a start bit. Even an output frame with a valid CRC could contain a byte never sent by the source.

In [port_ctl.v](../src/port_ctl.v), non-Ethernet byte inputs now keep LOOP and RUN independent of queue room. Every completed raw byte requests a push. The existing store accepts it or rejects it without overwriting queued data. Rejections set sticky overrun, increment `DROPS` up to 15 and feed the first-failure latch. Framed reception continues through the CRC; even one failed payload push invalidates the whole speculative chunk. The next valid chunk can use the freed space. Bank swaps still stop LOOP at the byte boundary. The optional Ethernet handshake, six SRAMs, scheduler, host map, programs and pinout are unchanged.

This is **detected loss, not lossless overload**. The counter measures rejected pushes, not missed symbols, total bytes lost to rollback, or the positions of gaps. A paused flow pauses dispatch, not reception. Timeout and malformed-symbol recovery still depend on the program. `FAIL_INFO` may already hold an earlier idle timeout. Use `STATUS[4]` and `DROPS` even if the first failure is not an overrun. For lossless transport use source pacing or end-to-end acknowledgments and retries.

## RTL evidence

[Scored stress captures](../reports/agg10a-saturation-rtl.json) use a 50 MHz model, host divider 50, a 5 MBd 8N1 sender, 704 seeded bytes and two outputs accepting one credit each per 937 clocks during the 94,000-clock stall. Both outputs are monitored; a single flow need not exercise both. Results include drain.

- **Raw:** 704 payload requests at the correct byte times. The queue rejected 266. All 438 admitted bytes were recovered in order, including 20 after the first loss. The original agg9b run delivered 436, with at least five bytes not explainable by deletion, and indicated no overrun.
- **Framed:** of 44 input chunks, 28 arrived intact (448 bytes). There were 158 rejected pushes plus 98 speculative bytes rolled back. The receiver reported one forward sequence gap and no CRC errors. A lost suffix cannot generate a gap until another chunk arrives.
- Both unpaced cases set overrun and saturated `DROPS` at 15. In a separate paced control, two receiver-confirmed windows of 352 bytes delivered 704/704 without overrun. The barrier is in the fixture, not the chip.

The scorer regenerates the source, checks all request values, positions and readiness, and reconstructs the admitted payload before using a separate pin decoder to validate CRC, ordering and content. `gate_edges_matched: null` means no gate trace was supplied. A gate comparison must also reproduce the per-lane edge times relative to traffic start. These tests are not a proof of all protocols, electrical timing or fabricated performance.

The `saturation_boundary` test pauses two flows in AUTO. It checks exact counts below saturation: seven raw pushes and five framed pushes rejected. Two more bytes from the failed frame must be discarded, and a following two-byte frame must fit. Both ports must report overrun as the first failure after an explicit clear during live traffic. It then resumes dispatch and verifies fresh payloads without resetting or reprogramming the receivers. The test passed at both host dividers 8 and 50. The independent decoder recovered 802 bytes across 58 output frames in each run. The four historical protocol profiles and the 4,025-byte live replacement trial also passed at divider 50.

## Physical revision: agg10a → agg10b

`agg10a` passed the ten functional gate regressions and three additional post-route overload/recovery tests. [Gate replay](../reports/agg10a-saturation-routed.json) matched the RTL raw and framed traces edge for edge. These use functional cell models, not SDF. The timing report showed +2.185889 ns worst setup and +0.111400 ns worst hold, **but the layout failed electrical checks**. Slow-corner rising transition times on port 3 `A_DIN[8]`, `[10]` and `[11]` were 0.683646, 0.733154 and 0.628795 ns against a 0.595200 ns limit. The independent Magic check also found 223 markers: 164 exact matches plus 59 fragments of 28 vendor reference rectangles, with zero area difference. This explains the markers but does not pass strict Magic.

The three delay cells drove wires around the SRAM from below its south edge. `agg10b` keeps the delay cells for hold, adding a non-inverting `sg13cmos5l_buf_4` per affected net alongside the east edge. [The physical hook](../tools/agg_drive.tcl) identifies sinks by SRAM pin and checks placement, fanout, driver type and connectivity. It runs after RC restoration, before legalization and global rerouting. No change to RTL, SRAM views, signoff constraints or routing limits. To reproduce `agg10a` from the same source, omit only the `agg_din_repeaters` call in a **separate** snapshot of `tools/agg_repair.tcl`.

The first `agg10b` attempt stopped at step 45: `insert_buffer` tried to update stale incremental parasitics (`EST-0104`). The retry is named `agg10b2`. It makes the split directly in the placement database before the stock legalization and full global reroute, rather than asking the resizer to update an obsolete estimate. Do not use the failed run as a routed result.

## agg10c: routed electrical check

The three targeted nets passed on `agg10b2`, but port 3 DIN[3] and port 1 DIN[6] now exceeded the 0.5952 ns slow-corner limit. Instead of adding another exception for each failing bit, the revised hook scans all 96 DIN pins, selecting exclusive nets driven by a hold delay cell on the back side of a macro. It added 13 repeaters at ports 1 and 3. The two new failing pins improved to 0.101189 and 0.114224 ns respectively. The slowest of the 13 rechecked rises was 0.150162 ns.

At step 58, worst nominal-extraction setup and hold across all three corners were +2.142022 ns and +0.134223 ns. Slew, capacitance, fanout, detailed routing, antenna and critical disconnect counts were zero. This is **not** a full signoff or Magic result. The `agg10c` layout predates the new protocol slot; results do not apply to agg12.

Compare the two unpowered netlists immediately after step 45:

```sh
base=${IHP_HOME:-$HOME/jane-street-asic}
python3 tools/agg_din_compare.py \
  "$base"/agg10a/runs/wokwi/*-project-aggdrivepostgrt/*.nl.v \
  "$base"/agg10c/runs/wokwi/*-project-aggdrivepostgrt/*.nl.v
```
[The checker](../tools/agg_din_compare.py) removes exactly the 13 expected buffers in memory and requires the rest of the original netlist text to match. This passed on the `agg10c` post-GRT netlist. All 13 additions had `VDD(VPWR)` and `VSS(VGND)` in the powered view. The two runs also had byte-identical synthesis netlists and matching resolved configurations after normalizing the build directory.

For a focused extracted replay, run [agg_din_sta.tcl](../tools/agg_din_sta.tcl) with `sta -no_splash -exit` in the pinned image, mounting the design and PDK read-only at the original paths. Set `RUN` to the absolute `runs/wokwi` directory, `PDK_ROOT` and `PDK` as in `tools/ihp.sh`, and `CORNER` to each step-58 corner name. Verify full-design slew, capacitance, fanout and timing as well as the 13 endpoints. Routing and physical signoff are separate checks; passing the comparison alone is insufficient.

## Reproduce

Use the project Python environment with Icarus 12 for RTL. The simulator's working directory changes, so use absolute capture paths. Do not run two filters of the same target and divider in one build directory concurrently.

```sh
export AGG_HOST_DIV=50
AGG_CAPTURE="$PWD/pressure.json" python test/run.py agg_pressure
python tools/agg_pin_audit.py pressure.json
python tools/agg_saturation.py pressure.json pressure.json
python test/run.py agg_paced
python test/run.py agg_change
python test/run.py agg_heldout
python test/run.py agg
python -m unittest discover -s test -p test_agg_saturation.py
for task in agg_rx agg_headers alloc_policy dispatch host_swap; do
  yowasp-yosys "formal/$task.ys" || exit 1
done
```

[Controller induction](../formal/agg_rx.v) checks LOOP and re-arm behavior, swap inhibition, rejected-push accounting, first-failure priority and framed rollback at the controller interfaces. The same harness fails on the old controller. It does not prove the analog wire or SRAM implementation.

For functional gate replay use a fresh output directory and the recorded SHA-256 of the specific mapped netlist. The default netlist is the final routed view; `--netlist` is for explicitly labeled intermediate views. Gate simulation uses Icarus 13 with IHP functional models, not SDF.

```sh
python tools/agg_gates.py "$build" --trial pressure --trial-sha256 "$sha" \
  --tests raw_stress,overflow_stress,saturation_boundary --out "$out"
python tools/agg_saturation.py pressure.json pressure.json --gates "$out"
```
