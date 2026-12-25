# AGG14 Bench

Run `python bench/serve.py` from the repository root, then open **http://127.0.0.1:8714/**. Requires Python 3.10+ and `iverilog` / `vvp` on PATH. Tested with Icarus 12. No web packages, CDN, serial driver, JTAG or board required. The server binds to loopback only, accepts one listed case at a time and does not program a device. Stop with Ctrl+C when idle. Restart after source changes.

Select **AUTO · throttle** for the first experiment. Expect several minutes of simulator time: the test serializes every configuration packet and reply at the actual host divider. It does not run in real time. Check the policy readback, frame count, delivered bytes, latency, and recorder comparison. Then try **Integrity audit**, which rechecks the newest passing RTL capture from the current sources and requires twelve damaged copies to fail. A replay is not another throughput measurement. Export JSON saves the run record; the larger raw files remain local.

CLI alternative:

```sh
python bench/runner.py pressure-auto
python bench/runner.py fan-3-3
python bench/check_capture.py sim_build/bench-runs/RUN_ID
iverilog -g2012 -s recorder_tb -o sim_build/rec.vvp bench/fixture.v bench/recorder_tb.v
vvp -n sim_build/rec.vvp
```

The server imports completed CLI records and keeps the last 50 in view. A run directory has a unique ID, snapshot, `commands.txt`, simulator logs, `capture.json` and `result.json` when successful. Failed attempts can have partial logs and no capture. Do not discard failures or count an expired simulator watchdog as a payload error. The source hash covers the RTL, testbench, runner and scoring dependencies, not the GUI. The report includes the capture SHA-256. The runner does not infer hardware availability from a connected USB cable.

## What runs

- `fan-1-5` through `fan-5-1`: first N ports send 64 deterministic 8N1 bytes each at 5 MBd. All remaining ports are eligible framed outputs at a four-clock SCK bit pitch. All use AUTO. This measures a finite burst; eligible does not imply equally utilized or sustained capacity.
- `pressure-drr`, `pressure-urgency`, `pressure-auto`: identical 240/120/60-byte sources at 5/2.5/1.25 MBd share two outputs with four- and ten-clock pitches. Port 3 receives only a four-clock credit pulse per 900 clocks during ticks [2000,26000). The host reads the policy at idle, while loaded and after drain. AUTO must show 2 → 3 → 2. It receives no host policy updates during the test.
- Stimulus is generated in [fixture.v](fixture.v), outside the ASIC. The simulator separately logs all incoming pin transitions and rising output clock edges. The Python scorer regenerates the intended waveform, checks the tagged control replies, rejects malformed output frames and compares CRC, per-flow sequence and exact payload against the original source. It checks FILL, SENT, DROPS and monitor faults, compares all recorded BRAM words to observed edges and checks a sample via the host interface. The raw pin log and BRAM dump are **simulation-only** validation paths. They must not be presented as independent external board observations.
- Goodput uses only verified payload from the first UART start through the end of the last sampled frame CRC, inclusive. The 40 initial idle clocks, control exchange, trailing observation window and PC readback are excluded. Per-byte latency is from the end of the input stop bit until the complete CRC-checked frame and all its earlier sequence numbers are available. p99 is nearest rank. Trace steps are cumulative bytes available in order, not instantaneous link speed.

## First scored campaign

The [eight-case RTL report](../reports/agg14-bench-rtl.json) covers 2,220 bytes in 332 frames, no drops, and twelve rejected mutations per case. Regenerate with `python bench/report.py DIR1 DIR2 DIR3 DIR4 DIR5 DIR6 DIR7 DIR8` using one completed run directory per case. The report builder checks raw logs, host responses, input snapshots, capture hashes, decoded results and negative controls. The first Windows batch hit the original wall timeout on seven cases. The report is from a complete separate Icarus 12 Linux run with a longer wall guard and identical simulated timing.

The highest goodput for these short bursts was 11.479 Mb/s for 4→2. For 2→4, output lanes carried 163, 6, 163 and 6 wire bytes: all outputs were exercised, but not evenly. In the mixed-rate trial, AUTO delivered 4.556 Mb/s, DRR 4.484 and forced urgency 3.237. The slower output carried 515 wire bytes under forced urgency versus 294 under AUTO, so urgency finished much later even though it used fewer frames. This single alignment does not predict the best policy on other traffic. Sweep start phases and seeds before drawing a general conclusion.

## Continuous traffic — not repeated bursts

On Linux/WSL with the pinned LibreLane image already present, run `bash bench/stream.sh` or `bash bench/stream.sh --per-flow 15000000` for 30 seconds of simulated input. The script prints the private run directory. `long/progress.log` reports offered traffic only. `result.json` is valid only when the independent checker exits successfully. `python3 bench/stream.py verify RUN_DIR/long --per-flow 15000000` repeats the check without simulation. Large traces can occupy hundreds of megabytes.

[The first continuous run](../reports/agg14-stream-3m.json) used the Verilated ASIC, not the FPGA recorder or a board. Three back-to-back 5 MBd 8N1 inputs, three eligible 12.5 MHz synchronous lanes, AUTO, one reset and one configuration. No host action occurs between first start and final drain. The observer checks edge pitch and output ownership, then records each byte's lane and last edge. Python independently regenerates the three random sources, checks control reply CRCs, frame flags and CRCs, orders 12-bit sequences modulo 4,096, verifies every byte, and checks final FILL, DROPS and wrapping SENT registers. The output capture is a file, not a 1,024-word hardware RAM.

3,145,728 bytes arrived across 868,830 frames. Each flow passed 70 sequence wraps and 16 SENT wraps; the all-zero final SENT bytes are expected, not proof of delivery. The 20 complete 100 ms windows contained 149,979–150,006 verified payload bytes apiece. Goodput including 792 drain clocks was 11.9999 Mb/s at a 12 Mb/s offered payload rate. This is not a saturation ceiling. Verilator logged `UNOPTFLAT` on the scheduler's ready/pop network; retain `compile.log` for review. The simulation converged, but it is not an electrical or timing test.

## Physical sensor view

**Sensors** is read-only. It shows the last 300 readings and marks a stale feed after four seconds. It never connects to USB or starts a test itself. After wiring review, explicit programming authorization, volatile loading of the verified B14 v1 image and fresh reset, the separate Windows acquisition command is `python bench/sensor_feed.py --board --seconds 60 --hz 4`. It verifies AGG1, the fixture and both sensor identities, checks accelerometer standby, enables measurement temporarily and restores the original power setting on exit. Acquisition is host-paced, with raw XYZ and separate temperature reads no faster than 2 Hz. Missed deadlines are skipped, not filled synthetically. `sim_build/bench-sensors/` holds timestamped readings and the latest view. The UI's hardware benchmark controls still stay disabled. No external sensor board is needed for these two onboard devices.

`python bench/test_endurance.py` uses an isolated register model and synthetic fault cases to test wraparound, corruption, abort, wrong-image rejection and stale readings. It does not validate the physical sensor buses or supply readings to the live dashboard.

## FPGA boundary

[Build only](build.tcl): run `vivado -mode batch -source /absolute/path/to/bench/build.tcl` from a fresh, empty directory. The [first implementation report](../reports/agg14-bench-fpga.json) identifies both the inputs and bitstream. Target: Nexys 4 DDR Rev C, xc7a100tcsg324-1. The design retains the sensor fixture's 100→50 MHz clocking, 1 MBd control UART, protected native ADXL362 and ADT7420 pins, and no PMOD assignments. LED0 shows reset release, LED1 sensor selection, LED2 capture active. Internal timing is not external timing. Neither the GUI nor the build flow opens hardware.

The fixture mirrors the input UART with another `host_port`. It uses five address holes in this specific core. It does **not** intercept register writes to the DUT, read internal queues, generate scheduler decisions or alter protocol timing. Both decoders see every request. Recheck the addresses and mirrored reply timing before using another core revision. On reset, replies come from the DUT. Use a fresh reset per trial. This first version has no host-side physical runner; board controls stay disabled.

- Write `0x0B` seed, `0x0C` RAM page 0–63, `0x0D` lane 1–5. Write `0x0E` mode 1–5 (number of sources) or 6 (mixed-rate) to start an idle recorder for 120,000 clocks. Seed 0x53 is used by the runner. No fixture traffic reaches external GPIO.
- Write `0x0F = 0xA5` to select monitor replies, zero to return to DUT replies. Only use monitor reads at the described addresses; the chip also sees those reads. Read `0x40..4A` for `B14`, ABI byte 1, active, bad-pitch/unowned-edge mask, partial-byte mask, overflow mask, UART errors, seed and mode. `0x52..5B` hold little-endian 16-bit record counts for lanes 1–5.
- Each lane independently stores 1,024 words. Read the valid portion of the selected page at `0x80..BF` **after capture ends**. A little-endian word is `(tick_of_eighth_rising_edge << 8) | wire_byte`. Unwritten locations are undefined; they may contain stale data. Reject any partial, overflow or pitch error. The standalone recorder bench exercises all 1,024 locations, one extra byte, partial data, spacing, output ownership and rearm. Full paged readout over physical FTDI remains to be tested.

## Hardware still to qualify

First target is an authorized internal loopback and native onboard sensor identity check. Next, use a separate reviewed PMOD image for Pico 2 W peer emulation and matched native-firmware benchmarks. The Arduino Uno is a candidate for legacy 5 V interoperability tests and the MSP430FR6989 for an independent low-power sensor peer. Confirm the Uno revision and the MSP430 board or carrier, then verify signal levels and any required translation before wiring. Do not reuse prior wiring, connect a 5 V signal to a Nexys pin, or assume that a board's supply label specifies every I/O voltage. Freeze the peer image, source data, pin plan and measurement rules before any unseen-protocol challenge.
