# agg13: programmable transaction slot

This revision keeps the six wire engines and their queues. It replaces the two mutually exclusive [agg12](agg12.md) bus sequencers with [one shared link](agg-link.md) and adds a programmable controller. There is still **one** extension slot: this is not simultaneous SPI and I²C. The old `agg_spi.v` and `agg_i2c.v` are reference models only. Neither is on the chip source list.

## What changed

- Native descriptors bypass instruction fetch. The shared link implements the four old roles, including SPI words up to 16 bits and I²C repeated START, stretch, ACK, timeout and recovery. Native transactions retain all 16 TX and 16 RX bytes. Select native mode by clearing bit 7 of `0xf4` (reset default).
- With `0xf4[7]=1`, a controller executes TX memory as **16 bytes total of code and literals**. Load only while the slot is released. One instruction is fetched per byte, with no extra program RAM. RX still holds 16 bytes. There is a separate 8-bit accumulator, not an extra 16-byte buffer. The wide data path, AUTO scheduler and live program banks on the six original engines do not execute this code.
- Timer sharing is physical: the link's 21-bit counter times native phases, instruction delays, waits, and the gap after successful publication. It cannot count a polling interval during backpressure. A single TX write address handles host writes when disabled or incoming target writes while enabled.
- `CALL` invokes the configured, fixed-function fast path at a chosen TX offset. One program can invoke it repeatedly, but cannot change between SPI and I²C or change its native descriptor in flight. The accelerators are **not** microcoded. The slower `exchange`, sample, wait, branch and drive operations can implement other wire behavior without using either native transaction mode.

## Programming contract

Use [live/steps.py](../live/steps.py) to build a `Transaction`. Its `writes()` loads a complete TX image padded with FAIL. Register commands, queue configuration, locks, poll interval and status are as in [agg12](agg12.md). Bits 4:0 of `0xf4` retain the publication prefix skip. The slot rejects scripted target mode. `0x30[5]` selects open-drain operation and I²C CALL, otherwise push-pull and SPI CALL. In open-drain mode the hardware suppresses drive-high even for invalid electrical requests. Scripts require the extension owner fields free and wide mode off. In open-drain mode UO6 remains external to the script: park /CS high where needed. The isolated Nexys sensor wrapper selects **neither** onboard device for arbitrary programs.

Input sources `0..3` are synchronized UIO6 (D0), UIO7 (clock), UI6 (DI), and accumulator bit 0. The low nibble is `n` below. Hex opcodes:

- `00` success, `01` fail, `02` append accumulator, `03/04` assert/deassert selected SPI CS, `05` fail on odd accumulator parity, `06` complement accumulator, `07` drive D0 from the MSB then shift left, filling with zero. `07` releases the clock pin.
- `1n` set two output enables `n[3:2]` and two values `n[1:0]`, clock in the upper bit of each pair. `2n/3n/4n` consume `(n+1)` times 1, 32 or 2048 clocks, respectively. Drive and control instructions also take clocks.
- `5n` wait for source `n[1:0]` to equal `n[2]`; timeout when elapsed reaches 512 clocks if `n[3]`, otherwise 2²⁰. This is a level wait. Use high then low to detect a new falling edge. Matching on the limit wins.
- `6n` sample source `n[1:0]` into the accumulator LSB, shifting left. Every eighth sample automatically appends a byte. `7n` execute the next instruction only on matching level; otherwise skip it.
- `8n` counted jump to address `n`. By default a loop runs eight times, then resets to eight. `Cn` sets the next loop to `8*(n+1)` iterations. There is one loop counter, no stack.
- `9n` call the active native controller with TX starting at `n`, appending replies. Code and literal ranges may overlap by design. `Dn` load accumulator from TX address `n` and reset the sample count.
- `An` clock one MSB-first bit using the rate register (at least 5) as the delay setting. Output the MSB, or force a one with `n[3]` (release in open-drain mode). Observe SCL high in open-drain mode before high dwell. Sample source `n[1:0]` and append as for `6n`. Instruction overhead makes this **slower** than native SPI. `Bn` drive clock from `n[0]` and D0 from the MSB without shifting.

Successful END releases the slot's driven lines and permits publication. Errors also release drive, suppress publication of that transaction and stop repeats, but leave received bytes readable for diagnosis. Codes 1–4 come from CALL, 5 means explicit failure, parity or timeout, and 6 is a program limit or invalid instruction. Falling off byte 15, skipping off the end, RX overflow, or exhausting 255 non-END instructions fails closed. The instruction budget is not a wall-clock limit. A live abort can truncate a bus transaction, and cannot retract bytes already handed to a queue. Stop repeating, wait for idle and release before normal reprogramming.

## Examples and evidence

All examples use **the same RTL**; only register writes differ. See `test/test_agg_steps.py` and `test/test_agg_humidity.py`. These are digital peers, not measurements on a physical wire.

- `shift_byte(0xa7)` uses eight primitive exchanges to receive `95`, without CALL. Another image uses two CALLs to send `0b02` then `0506`, appending `7e337e33`.
- `probe_address(0x48)` uses primitive exchanges and open-drain GPIO on an initially idle, single-controller bus. It samples the address echo, handles a peer holding SCL low, issues STOP and branches on ACK/NACK. This limited program is not a replacement for all native I²C features.
- `reply()` receives a pulse-coded challenge LSB first, validates even parity and returns the complemented byte in subsequent peer-initiated read slots. This is a custom exchange, **not** a 1-Wire stack. The host neither computes nor times the response. The standalone `agg_reply` bench exercised all 256 input bytes: 128 complements, 128 silent parity failures and eight negative controls. The default bench fast-forwards two timeout waits. A second run used the full 2²⁰-clock waits (4,224,388 total clocks); it had the same 512 low pulses, each 353 clocks long. Both runs model aligned edges and a registered open-drain output, not analog bus behavior. The whole-chip 50 MHz DIV=8 and DIV=50 RTL pin peers saw `53 → ac`, `c6 → 39`, and silence with error 5 for `52`. Observed clamp onset was four clocks (80 ns) after the aligned peer edge, width 353 clocks (7.06 µs). Those figures do not include physical pad delay, asynchronous phase or line rise time.
- `dht22()` is a 16-byte, one-shot, pulse-width humidity sensor reader. It requests a response, synchronizes to the acknowledgement and samples 40 variable-width bits. The host checks the five-byte checksum and converts units via `decode_dht22()`. At DIV=50 the external RTL peer measured a 1.22882 ms request and returned `022b00f320` (55.5% RH, 24.3 °C) and `02a680365e` (67.8% RH, −5.4 °C). Deliberate corruption `022b00f321` still reached RX and was rejected by the host, not the chip. The fixture supplies simulated sensor frames; it skips real sensor recovery time. The on-chip interval field is too short for a two-second measurement cadence; the application must enforce spacing. No external wiring is implied.

## Reproduce

From this revision (Icarus 12, project cocotb environment):

```sh
python test/run.py agg_link_compare
python test/run.py agg_shift
python test/run.py agg_reply
# Repeat without fast-forwarding either timeout in the standalone peer.
vvp -n sim_build/reply/bench.vvp +full_timeout=1
AGG_HOST_DIV=50 python test/run.py agg_transaction
AGG_HOST_DIV=50 python test/run.py agg_steps
AGG_HOST_DIV=50 python test/run.py agg_humidity
mkdir -p sim_build/poll
iverilog -g2012 -s agg_poll_tb -o sim_build/poll/test.vvp test/agg_poll_tb.v src/agg_{transaction,steps,link}.v
vvp sim_build/poll/test.vvp
for proof in agg_transaction agg_rx agg_headers host_swap dispatch alloc_policy; do
  yowasp-yosys formal/$proof.ys || exit 1
done
bash tools/ihp.sh probe NEW_UNUSED_NAME
```

`agg_link_compare` uses 6,578,013 compared clocks across four roles, 22 unchanged protocol tests and 19 negative controls. All seven DIV=50 native RTL capture files matched `agg12b` byte-for-byte, including the 246-byte mixed sensor/UART workload. All four script traces matched between DIV=8 and DIV=50 after excluding the divider field. The separate `agg_shift` matrix tests all 256 role/mode/order/width combinations against the **merged** module at a five-clock half-period. `agg_poll_tb` tests stalled publication, periods 0, 1 and 255, active write rejection, failure after EMIT and scripted target rejection. The six induction proofs cover interfaces and selected invariants, **not** arbitrary program correctness or complete bus equivalence.

For a gate trial use `tools/agg_gates.py BUILD --trial steps --netlist NETLIST --trial-sha256 HASH --out NEW_DIR --jobs 2` and then `python tools/agg_transaction_report.py sim_build/agg_steps-div50 NEW_DIR`. Use `transaction` and its corresponding RTL directory for native cases. The separate `humidity` trial is also supported. Functional cell models do not include SDF.

## Physical limit

[Machine-readable measurements](../reports/agg13a-primitives.json) are generated by `tools/agg_primitive_report.py` from the frozen snapshots. The first two whole-chip maps were 451,950.8994 and 451,099.8324 µm², both above the `agg12b` 450,735.4404 µm² baseline. Shared poll timing brought the third map to **449,195.7330 µm²**, 3,516 mapped flip-flops versus 3,562, still six SRAMs. The probe and `agg13a` build produced byte-identical synthesis netlists. These figures exclude physical buffers and routing. A small area reduction does not demonstrate routability, timing, power or DRC closure. `agg13a` requests 0.20 ns hold repair margin and 60% slew repair margin without changing signoff limits. No submission or hardware approval follows from these results.
