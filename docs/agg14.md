# agg14: one programmable phase controller

This worktree extends [agg13](agg13.md). The six ordinary engines, their program banks and the existing 16-byte transaction interpreter are still present. The new part is **inside the high-speed link**: the same phase list now controls both continuous-clock transfers and acknowledged open-drain transfers. It is a controller, not a new physical port. Only one extension transaction runs at a time.

## What is programmable

`live/phases.py` compiles up to four phases, each one byte, into the existing TX window. No host calls occur between phases, including direction changes, clock stretching or a repeated START. The original STA constraints and 50 MHz clock target still apply. This is **not** an arbitrary transition table: a short list selects predesigned hardware actions. Protocol-specific timing, safety checks and target-mode event handling are still in RTL.

- Write `0xf4` with bit 6 set and bit 7 clear. Bits 4:0 still skip a prefix on publication. Verify readback while disabled: `AGG1` identifies older chips too. Script and profile modes cannot be combined. The host helper checks readback before writing the TX bank and arming. The hardware refuses target mode and counts outside 1..12 for a profile.
- `TX[0:12]` holds **12 payload bytes**, and `TX[12:16]` holds up to four control words in wire order. Do not include the control words in the payload. The RX bank remains 16 bytes. Native SPI and I²C still have all 16 TX and RX bytes. Bank writes and role changes remain locked while active. The onboard Nexys sensor fixture isolates both sensors during profiles, just as for arbitrary scripts.
- In each word, bits 3:0 are width minus one, bit 6 repeats the word `0x33` times, and bit 7 ends the transaction. Slot 3 always ends. Every repeat-marked phase uses the same repeat count; unmarked phases run once. Each word occupies one byte through 8 bits and two little-endian bytes through 16 bits, independent of wire bit order. RX zero-extends. Direction controls whether a word consumes a TX entry, produces an RX entry, or both.
- With `0x30[5]=0`, bits 5:4 select `00` duplex, `01` TX, `10` RX on the shared D0 pin, `11` RX on separate DI. Rate, bit order, CPOL, CPHA and select come from the native descriptor. CS stays asserted across the list. Only a TX or duplex phase drives D0. There is no extra turnaround gap: verify the peer's output-disable and output-enable delays independently before connecting a real shared wire. These tests model digital edges, not contention currents.
- With `0x30[5]=1`, the clock and data pins are open drain. The first word has a START. Direction `00` writes a literal word with a START (repeated START after another phase); `01` writes without an extra START. Both check peer ACK and stop the list on NACK. `10` reads, ACKing intermediate words and NACKing the last. `11` reads and keeps ACK asserted into the following read phase. The host prohibits dangling continuations. End appends STOP. `0x31[7]` selects standard/fast timing; `0x31[2]` selects LSB first. Address bytes including R/W are supplied literally, not synthesized from `0x32`. This allows nonstandard framing. A 12-bit acknowledged word is **not standard I²C**.
- Full-word bounds are checked in hardware, not just by the assembler. Failure can leave a valid RX prefix but suppresses automatic publication and stops repeating. No undo is possible for external side effects. An illegal rate, NACK, capacity fault, timeout or explicit abort does not guarantee a retry. For a normal handover, request stop, wait for idle, then release the slot.

## Two examples

```python
from live.phases import Phase, transfer

# 9 command bits, a dummy bit, a pair of 12-bit readings on D0, then a DI tag.
command = transfer([Phase('tx', 9), Phase('tx', 1),
                    Phase('shared', 12, True), Phase('rx', 3)],
                   [0x136, 1], count=2, half=5)

# An open-drain device with a nonstandard 12-bit register and 12-bit readings.
register = transfer([Phase('address', 8), Phase('write', 12),
                     Phase('address', 8), Phase('read', 12, True)],
                    [0x90, 0xabc, 0x91], count=3, framed=True, fast=True)
```

The second image contains `90 bc 0a 91` at TX offset 0 and `07 1b 07 eb` at offset 12. The simulated device sees START, `90`, ACK, `abc`, ACK, repeated START, `91`, ACK; then it sends `f01`, `6ab`, `123`. The controller returns ACK, ACK, NACK, STOP and stores `01 0f ab 06 23 01` in RX. The peer deliberately stretches the first write. A different test runs the unchanged eight-bit I²C peer from agg12 at both timing settings.

## What is physically shared

The hardware reuses `rd` and `flag` as the phase index when not needed by native roles, `n` as the repeat count, and the existing timer's upper bits as two independently advancing byte cursors. One width decoder and bit-position circuit select the current bit. Sample, shift-out, word end, advance and completion events update the same data and clock registers for both electrical modes. The `NEXT` action is a low-clock decode step in the same state register, not a second sequencer.

The counter packing has a cost: **open-drain profiles time out after about 81.9 µs without a clock transition** (4095 clocks). Native I²C retains its 26.2 ms timeout. If a slave might stretch longer, use the native mode. The general script interpreter retains its own instruction semantics. Profile mode does not replace the old register-target behavior or implement a general-purpose peripheral engine.

A first integration misaligned the watchdog carry with the TX byte cursor; the 500-clock stretch changed the next command byte. Retained as a failed experiment, not an accepted result. The fix separates 4 watchdog bits, 4 TX-index bits and 5 RX-index bits above the 8-bit phase timer. `formal/agg_phase_safety.ys` checks actual RTL arithmetic across carries and register release. Reintroducing the original bad carry in a scratch copy fails the proof.

## Verification

Run from the repository root with the cocotb environment and Icarus 12:

```sh
PYTHONPATH=test:tools:. python -m unittest test_phase_host test_transaction_host
python test/run.py agg_phase_matrix
python test/run.py agg_link_compare
python test/run.py agg_shift
AGG_HOST_DIV=50 python test/run.py agg_phases
AGG_HOST_DIV=50 python test/run.py agg_framed_phases
for proof in agg_native agg_phase_safety agg_transaction agg_rx agg_headers host_swap dispatch alloc_policy; do
  yowasp-yosys formal/$proof.ys || exit 1
done
```

`agg_native.ys` fixes **only** profile enable low, not the phase data or role. The reference is `experiments/agg14/agg13_reference.v`, SHA-256 `85bc8a805b78957b816a67afd5f1b6674ccb451b0283ec7ba9ca064908da1564`. It proves link equivalence, not equivalence of the outer host registers, which intentionally change. `agg_phase_matrix` checks clock edges, exact words, direction, CS, RX alignment and rejected malformed transfers at the registered pin boundary. The top-level peers use the real UART register path. `phase_poll` independently decodes framed output into a reserved queue's expected stream. The tests are digital models, not external timing qualification.

## Measured results for agg14a

See [routing and buffer experiments](agg14-routing.md) for the six-pitch physical candidate and the measured cost of rebuffering. A clean initial global route is not signoff.

The [RTL report](../reports/agg14a-phases-rtl.json) and [functional synthesis-gate report](../reports/agg14a-phases-synth.json) cover the same seven DIV=50 trials. All seven traces matched, including the non-byte-aligned open-drain exchange, NACK/timeout, shared-wire direction changes and repeated polling. The scheduler delivered 14 bytes from seven polls in 14 chunks, zero drops, with 672 matching sampled output edges. The 1,538-case RTL matrix included 127 intentional rejections. Valid clocked transfers had no extra half-period cycles, including at five clocks per half-period (5 MHz at a 50 MHz core clock). These are digital results; the timing model does not include pad delay or analog contention.

I also ran [both independent peer benches](../reports/agg14a-peer-checks.json) on the integrated RTL. Opus's four seeds checked 5,600 clocked frames (4,168 ordinary and 1,432 intentional overflow cases). Neon's 115 boundary cases checked turnaround, aborts, exact capacity and cursor isolation after long polling gaps. These benches check the clocked profile, not the open-drain extension.

Whole-chip mapped cell area is 452,134.3428 µm², up 2,938.6098 µm² (0.65%) from agg13a. The mapping uses 3,517 resettable flip-flops versus 3,516, and the same six SRAMs. The isolated synthesis probe and full build produced byte-identical mapped netlists. This is not a post-route area or timing result. Recreate the reports with `tools/agg_phase_report.py` from the frozen verification snapshot and build directories; add `--gates synth` to compare all seven gate trials.
