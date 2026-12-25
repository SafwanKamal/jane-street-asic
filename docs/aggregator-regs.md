# Aggregator registers and port controller

See [AGG17 extensions](agg17.md) for the runtime RMII MAC, mixed jobs, event registers and STOP_RX. Those definitions supersede earlier optional Ethernet modes below.

Contract between `agg_top` (RTL), `live/agg_host.py` (host) and the
reassembler. The [agg14 phase controller](agg14.md) uses the agg12 0x30–0x37 and 0xF4–0xFF ranges. Register 0xF4 bits 7:6 select 00 native, 01 phase list, 10 [bytecode](agg13.md), 11 invalid. Verify readback while disabled before enabling a program on a device that reports `AGG1`. Failover and retransmit are not implemented.

## Blocks

`agg_top` replaces `tt_um_safwankamal_fabric` behind the same Tiny Tapeout
ports. It instantiates `host_port` (ui[7] RX, uo[7] TX, DIV 50), six
`wire_engine` with `FABRIC_LONG FABRIC_STREAM_RX FABRIC_SHARED_STORE
FABRIC_BANKS`, a runtime `agg_mac` leasing ports 0 and 1,
six `port_store`, one `dispatch`, one `port_pins`, six port controllers and one [shared transaction slot](agg12.md).
`ena` gates nothing; `rst_n` resets everything.

## Register map (host bus, 8-bit address)

| Address | Name | Access | Meaning |
|---|---|---|---|
| 0x00–0x09 | PIN_CFG | RW | `port_pins` cfg_addr 0–9 (ports 0–5, extension pins 0–3) |
| 0x10+k | ROLE[k] | RW | [1:0] 0 off, 1 input, 2 output raw, 3 output framed · [4:2] flow of an input · [5] streaming RX (LOOP) · [6] external stream: slot ingress with bits 7:5 = 110 on the non-Ethernet build; Ethernet handshakes on the optional Ethernet build · [7] run |
| 0x18+k | ELIG[k] | RW | Flows output k may carry |
| 0x20+f | WEIGHT[f] | RW | DRR quantum in bytes. 0 pauses flow f in DRR and AUTO; forced urgency ignores weights |
| 0x28 | CHUNK_MAX | RW | 1–32 |
| 0x29 | RX_FRAMED | RW | Bit k enables framed input parsing on port k when `ROLE[k][1:0] == 1`; bit k writes are ignored while engine k is busy |
| 0x2A | WIDE_CFG | RW | Bit 0 enables the wide DDR output on ports 4–5 (dispatch lane 4); ignored while engine 4 or 5 is busy |
| 0x2B | ALLOC | RW | Write 0 DRR (reset), 1 urgency, 2 or 3 AUTO. Read bit 1 AUTO enabled, bit 0 current urgency state |
| 0x2C | MIN_CHUNK | RW | 1–32, urgency-mode coalescing target |
| 0x2D | MAX_AGE | RW | Urgency-mode age limit in units of 4 clocks |
| 0x2E–0x2F | PRIO | RW | 2-bit priority class per flow (0x2E flows 0–3, 0x2F flows 4–7) |
| 0x30–0x37 | TRANSACTION | RW | [Slot](agg12.md#registers-over-the-existing-crc-protected-uart): control, format, rate/address, lengths, command, status, RX count |
| 0x38+k | PROG_CTL[k] | RW | W: `0x01` CLEAR active bank (normal), `0x02` CLEAR active bank (streaming), `0x11` CLEAR inactive bank (normal, allowed while busy), `0x12` CLEAR inactive bank (streaming, allowed while busy), `0x04` request atomic bank SWAP, `0x08` request STOP_RX. R: `{stop_pending, rejected, stage_fault, stage_complete, stage_sel, swap_done, swap_pending, active_bank}` |
| 0x40+k | STATUS[k] | R | busy, fault, timed_out, mismatch, overrun, queue non-empty, rx_bad seen, program complete |
| 0x48+k | FILL[k] | R | Queue bytes stored / 2, saturating at 255 |
| 0x50 | HOST_ERR | R | Host UART framing/CRC error count |
| 0x51 | PIN_REJECT | R | Sticky pin-config rejection flag |
| 0x54–0x57 | TICKS | R | Free-running 32-bit clock counter (little-endian); reading `0x54` snapshots bits [31:8] for atomic reads of `0x55`–`0x57` |
| 0x58+k | RX_FLOW_ERR[k] | R | Framed input chunks dropped for header flow != `ROLE[k][4:2]`, saturating |
| 0x60+2f | SENT[f] | R | 16-bit bytes dispatched for flow f, low byte read snapshots the high byte |
| 0x70+2f | SEQ[f] | R | 12-bit next chunk sequence, same snapshot rule |
| 0x80+k | DROPS[k] | R | Rejected payload pushes, saturating at 15. Does not count additional bytes discarded by a framed rollback |
| 0x88+k | RX_CRC_ERR[k] | R | Framed input chunks dropped for CRC-16 failure, saturating |
| 0x90+k | RX_GAP[k] | R | Framed input chunks accepted with 12-bit sequence ahead of expected, saturating |
| 0x98+k | RX_DUP[k] | R | Framed input chunks dropped with 12-bit sequence behind expected (duplicate/stale), saturating |
| 0xA0+8k..0xA7+8k | PROG[k] | W | Append one program byte to engine k (two per word, low first) into the bank selected by PROG_CTL[k] (active or inactive). Any address in the window appends, so a 4-byte host write to the window base loads four bytes |
| 0xD0+4k..0xD3+4k | FAIL_TICK[k] | R | `TICKS` rounded down to 256 clocks, low byte zero (32-bit little-endian) |
| 0xE8+k | FAIL_INFO[k] | RW | R: `{valid, reason[1:0], pc[4:0]}` latched on the first failure since clear (`0` timeout, `1` mismatch, `2` overrun, `3` crc). W (any value): clear port k's failure latch |
| 0xF0–0xF3 | ID | R | "AGG1" |
| 0xF4–0xFF | TRANSACTION_DATA | RW | Program mode (0xF4 bits 7:6) and skip (bits 4:0), interval, completion count, page and eight-byte TX/RX window |

The five per-port counters `DROPS`, `RX_CRC_ERR`, `RX_FLOW_ERR`, `RX_GAP` and
`RX_DUP` saturate at 15 and read as zero-extended bytes. `HOST_ERR`, `SENT`
and the live `TICKS` counter are unchanged.

**agg10 candidate, not the agg9b layout:** a full queue no longer halts
byte-mode reception. The engine continues sampling, including while a flow
is paused. A rejected push sets sticky `STATUS[k][4]`, increments `DROPS[k]`
until saturation, and can latch failure reason 2. An earlier failure such as
an idle WAIT timeout stays first; clearing `FAIL_INFO` does not clear overrun
or `DROPS`. Neither a zero counter nor a valid output CRC establishes
end-to-end delivery. Output sequence numbers are assigned **after** ingress.
Pace sources for lossless operation or include source sequence numbers and
provide acknowledgment/retry outside the chip. See [overload tests](agg10.md).

ROLE, active-bank PROG (`stage_sel == 0`), and active-bank PROG_CTL (`0x01`/`0x02`)
writes for port k are ignored while engine k is busy or a swap is pending; a
sticky `rejected` bit in `PROG_CTL[k]` (bit 6) records the rejection. RX_FRAMED[k]
writes are ignored while engine k is busy, and WIDE_CFG writes are ignored while
engine 4 or 5 is busy. WEIGHT and
CHUNK_MAX may change at any time and take effect at the next grant.

## Hardware mode selection

Write `0x02` once to `ALLOC` to enable AUTO. Set a nonzero `WEIGHT` for
all flows to be served. No polling, interrupt or host decision is needed.
`ALLOC` then reads `0x02` in DRR and `0x03` in urgency; writing either
value keeps AUTO enabled. The transition applies to subsequent grants, not
to bytes in flight. See [the selector rules](aggregator-alloc.md#automatic-selection).

## Dual-bank program swap (`FABRIC_BANKS`)

Each engine's 64-word program SRAM (words 0–63; `port_store` owns words 64–255)
is split into two 32-word banks: bank 0 (words 0–31) and bank 1 (words 32–63).

- **Staging while running**: writing `0x11` (normal) or `0x12` (streaming) to
  `PROG_CTL[k]` clears the *inactive* bank and sets `stage_sel = 1`. Subsequent
  writes to `PROG[k]` append words to the inactive bank without stalling or
  disturbing the running engine (writes defer to cycles where the engine is not
  fetching). Exceeding 32 words sets `stage_fault`.
- **Atomic swap**: once the inactive bank holds a complete, non-empty,
  fault-free program (`stage_complete = 1`), writing `0x04` to `PROG_CTL[k]`
  requests a swap (`swap_pending = 1`, `swap_done = 0`). The swap executes only
  at a safe point when the engine is idle (`!busy`):
  - Per-byte programs and BSHIFT2 frames finish their current run and hold off
    launching the next run until the swap completes.
  - Streaming RX (`LOOP`) deasserts `more` while `swap_pending` is set so the
    engine retires the in-flight byte cleanly through `done_valid` and drops
    `busy` at the `LOOP` boundary, swaps banks in one cycle, and immediately
    re-launches the new bank with no lost or duplicated byte.
- **Completion and rollback**: when the swap takes effect, `active_bank`
  toggles, `swap_pending` clears, and `swap_done` (bit 2 of `PROG_CTL[k]`) goes
  high. The previous active bank remains intact in the inactive half, so
  writing `0x04` again rolls back atomically.

## First-failure timestamp

A free-running 32-bit `TICKS` counter increments every clock in `agg_top`. Each
port stores only `TICKS[31:8]`, preserving the 85.90 s wrap period at 50 MHz
with 5.12 µs resolution. The host reads the start of the 256-clock interval;
use `FAIL_INFO.valid` to distinguish an early failure from a cleared latch.
The port latches `{tick_hi, reason, pc}` on the first failure (`timeout`, `mismatch`,
`overrun`, or `crc` — including Ethernet `rx_bad` and framed-input CRC-16
failures) after reset or after the host clears the latch by writing any value to
`FAIL_INFO[k]` (`0xE8+k`). Subsequent failures do not overwrite the latched
record until cleared.

## Port controller

| Role | Behaviour |
|---|---|
| Off | The engine only receives host program commands |
| Input | With run set and a complete program, RUN whenever idle. Each LOOP emit, or a valid result at the end of a run, pushes `result` into the port queue. With Ethernet set, `rx_push` pushes `rx_data` and `rx_ready` follows queue room. On byte inputs, `more` stays asserted until a swap is pending, independent of queue space. For Ethernet only, `more` and `rx_ready` require `used + 4 <= 384`. A rejected push increments DROPS and sets overrun |
| Input framed (`ROLE[k][1:0] == 1` and `RX_FRAMED[k] == 1`) | Receives bytes from its engine as for plain Input, but parses back-to-back chunks (`hdr0 = flow<<5 \| (len-1)`, `hdr1 = seq[7:0]`, `hdr2 = seq[11:8]<<4 \| flags`, `len` payload bytes, CRC-16/CCITT-FALSE low byte first). Header and CRC are stripped; payload bytes are pushed speculatively into `port_store` (invisible to the reader until committed). At the CRC high byte: CRC failure increments `RX_CRC_ERR[k]` and rolls back; otherwise header flow != `ROLE[k][4:2]` increments `RX_FLOW_ERR[k]` and rolls back; otherwise 12-bit modular `(seq - exp_seq)` is checked: behind (`bit 11 == 1`) increments `RX_DUP[k]` and rolls back; ahead (`1..2047`) increments `RX_GAP[k]`, commits the payload and advances `exp_seq = seq + 1`; exact match (`0`) commits and advances `exp_seq = seq + 1`. Committed bytes are scheduled under the port's configured flow `ROLE[k][4:2]`. Queue overrun during payload rolls back the chunk |
| Output raw | When idle and dispatch presents a byte, RUN with that byte and pop it. With Ethernet set, RUN starts the frame program and `tx_data`, `tx_valid`, `tx_eof` = `o_last` and `o_ready` = `tx_pop` stream one chunk per frame |
| Output framed | Sends `hdr0 = flow<<5 | (len-1)`, `hdr1 = seq[7:0]`, `hdr2 = seq[11:8]<<4 | flags`, the payload, then CRC-16/CCITT-FALSE over header and payload, low byte first. One RUN per byte as for raw |

Framed output needs the chunk length when the chunk starts. `dispatch`
receives each queue's byte count and fixes the length at grant as
min(count, CHUNK_MAX, deficit), reported on `start_len`. A granted chunk
never closes early. `o_valid` may pause while a queue refills.

## Receiver

The host or a second chip hunts for a header whose CRC checks, then reads
exactly len payload bytes. Per flow it orders chunks by 12-bit sequence
with wrap and reports gaps. Raw outputs carry no header.

Hardware framed input does **not** perform byte-by-byte CRC hunting for
resynchronisation: it assumes back-to-back chunk framing from the sender. On a
CRC failure, the chunk is counted in `RX_CRC_ERR[k]`, rolled back, and parsing
resumes at the next byte after the failed chunk's CRC. If `hdr0[4:0]` (the
length field) itself was corrupted so chunk boundaries drift, the host must
re-synchronise by resetting the port (`PROG_CTL` CLEAR or toggling `ROLE`/`RX_FRAMED`).
