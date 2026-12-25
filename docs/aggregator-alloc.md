# Idle resources and hardware allocation · v0

19 December 2026. Applies to the six-port aggregator (`agg_top`). Areas are
IHP SG13CMOS5L typical-corner synthesis, before placement.

## What each port owns

| Resource | Per port | Note |
|---|---|---|
| Engine | 23,041 µm² | One program at a time |
| Program memory | 64 words of 256 | Programs use 11–32 words |
| Queue memory | 384 bytes of the same SRAM | Only input roles write it |
| Port controller | 7,883 µm² | Input and output logic both present |
| Pins | ui, uo, uio | UART in uses one, SPI out uses two |

## Idle resources by configuration

| Configuration | Idle queue memory | Idle program memory | Idle pins | Throughput limit |
|---|---|---|---|---|
| 3→3 | 1,152 of 2,304 B (50%) | ~70% | UART inputs leave uo and uio free (6 pins) | Sum of the three outputs |
| 5→1 | 384 B (17%) | ~70% | Five UART inputs leave 10 output pins free | The single output |
| 1→5 | 1,920 B (83%) | ~70% | Output ports leave ui free (5 pins) | The single input |
| 2→4 | 1,536 B (67%) | ~70% | Mixed | Min of the two sides |

Three findings.

1. **Output ports never use their queue.** In 1→5, 83% of the buffer memory
   sits idle while the one input absorbs bursts with 384 bytes.
2. **Input ports leave their output pins unused.** In 5→1 with UART or
   sensor inputs, ten output pins are idle while the one output is the
   bottleneck. A wide output can harvest them (see the wide-port design).
3. **The baseline DRR policy does not estimate demand.** DRR shares follow fixed weights.
   Chunk size follows `chunk_max`. Neither reacts to how fast each input
   fills or how close it is to overflow, so under oversubscription the chip
   can drop bytes from one input while serving another with slack.

What already adapts in hardware: outputs pull, so a faster output takes more
chunks, and DRR is work conserving, so an idle flow's share goes to the
others at once.

## Useful throughput

Useful throughput counts payload delivered in order, excluding headers,
CRCs and bytes dropped at a full input queue. With a 5-byte overhead per
chunk, a 1-byte chunk is 17% useful and a 32-byte chunk 86%. Under
oversubscription every dropped byte is lost useful data. Two hardware levers
therefore matter: chunk size and which queue is served before it overflows.

## Allocation unit (dispatch v4)

A hardware state machine inside `dispatch`. The host sets policy once. No
feedback to software is needed while it runs.

### Per input port state

| Register | Width | Update |
|---|---:|---|
| `rate` | 8 | Bytes pushed per 256 clocks, exponential average with weight 1/8, updated every 256 clocks |
| `age` | 10 | Clocks since the oldest queued byte arrived, saturating. Reset when the queue empties or a chunk is granted |
| `wait` | 4 | Grants given to other ports while this one was a candidate, saturating |

### Ripeness (coalescing)

A candidate port is **ripe** when any of these hold:

* `count >= min_chunk` (host, 1–32, default 16)
* `age >= max_age` (host, clocks, default 512)
* `wait` saturated (starvation override).

Only ripe candidates may be granted (no immediate idle fallback). This keeps
chunks large even when outputs are faster than inputs and bounds the added
latency by `max_age`.

### Urgency

For each ripe candidate compute slack = free queue bytes and rate. The
port whose queue would overflow soonest wins:

```
urgency = rate * 2^priority / (free + 1)      compared by cross-multiplication
```

`priority` is the flow's 2-bit class from the host (replaces 8-bit weights
as the policy input; weights remain as DRR quanta for the fair mode). Ties
go to the larger `wait`, then round robin. A port whose `wait` saturates
wins outright, which bounds starvation.

### Modes

`ALLOC` selects `0` DRR (v3 behaviour), `1` urgency with coalescing or
`2` automatic selection. All keep a single grant per clock, fixed chunk
length at grant and exclusive port and flow locks.

### Automatic selection

The hardware selector in `src/dispatch.v` samples committed `q_count` for
all six ports every clock. A port participates if it is an enabled input,
its flow has a nonzero weight, and at least one output eligibility mask
includes that flow. Output readiness is deliberately not required. A stalled
but eligible destination can cause pressure. A zero weight blocks new grants
in both AUTO states; forced urgency remains independent of weights.

* Switch to urgency when any participating queue contains at least 8 bytes.
* Return to DRR when all participating queues have fewer than 4 bytes.
* Between these thresholds retain the previous mode. This is hysteresis,
  not an estimate of throughput optimality. The 8-byte threshold is above
  the 3–6 byte peak SRAM use observed in the lighter reference bursts.

One global policy drives new grants. A grant on the switch edge belongs to
its old policy. At that edge, clear shared deficit/rate and round-robin
state, including the sampling phase; never reinterpret credits as rates.
Existing chunk ownership, remaining lengths, output rotation, queue ages,
wait counters and sequence/byte counters continue normally. After a switch
to urgency, the arrival-rate estimator has to warm up again.

`formal/alloc_policy.ys` proves threshold, override and edge behaviour.
`formal/dispatch.ys` checks safety and state clearing under arbitrary mode
changes. The 21-grant starvation bound in `formal/alloc.ys` applies to
continuous forced urgency only, not across arbitrary changes. The AUTO
pin tests in `test/test_agg.py` include back-to-back changes in demand,
paused flows, manual override and recovery.

In the [six AUTO trials](../reports/agg-auto.json), 1→5 and 3→3 matched
[forced DRR](../reports/agg-rtl.json) exactly in completion time. Both 5→1
bursts switched to urgency 801 clocks after ingress began and returned to
DRR before the final chunk finished. Their wall times were 383.24 and
1,760.84 µs, each 2.02 µs longer than forced urgency. These finite RTL
bursts test the chosen watermarks, not arbitrary sustained traffic or
physical chip performance.

## Proof obligations (k-induction)

1. Existing: exclusive pops, flow and port locks, provenance, exact chunk
   length, sequence and byte counters.
2. Work conservation: if an output needs a chunk and some eligible candidate
   (ripe in `ALLOC_MODE = 1`) exists for it, a grant occurs to some output
   within P clocks.
3. Starvation freedom: a candidate that stays eligible for an output that
   keeps requesting is granted within `wait_max + P` grants.
4. Coalescing bound: a queued byte's port becomes ripe within `max_age`
   clocks.
5. Mode 0 equivalence: with `ALLOC_MODE = 0` outputs equal dispatch v3
   cycle for cycle (equivalence check against the v3 netlist).
