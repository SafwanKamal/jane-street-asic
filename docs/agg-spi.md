# Aggregator SPI engine

`src/agg_spi.v` is a 50 MHz full-duplex SPI controller and peripheral core with
no internal byte memory. Both roles share one 1..16-bit bit/word engine across
all four SPI modes (`CPOL`/`CPHA`) and both bit orders (MSB-first and
LSB-first), using external 16x8 TX and RX byte banks.

## Integration

- Clock is 50 MHz with synchronous active-low `rst_n`.
- `sck_i`, `cs_i` and `di` must already be synchronized (two flops). `sck_o`,
  `cs_o`, `dout` and `dout_oe` are registered; one further output register in
  the top-level wrapper (`agg_transaction`) is accounted for.
- `enable=0` aborts immediately without pulsing `done`, clears `busy`, `error`
  and `rx_valid`, deasserts `cs_o=1`, tristates `dout_oe=0`, and tracks
  `sck_o=cpol` (while `rst_n=1`) so enabling never glitches SCK. The input
  edge-tracking flops keep running while `rst_n=1`.
- Hold `target`, `cpol`, `cpha`, `lsb`, `half_period`, `count`, `bits_m1` and
  TX bytes stable while `busy` or while enabled as a target. Change `target`
  only with `enable=0`.
- `tx_data` must follow `tx_index` combinationally. Capture `rx_data` at
  `rx_index` on clocks where `rx_valid=1`. All `rx_valid` pulses finish at
  least one clock before `done`, in strictly ascending `rx_index` order
  (`0 .. nbytes-1`).
- `done` is one clock wide and pulses on both success and failure. `error` is
  valid with `done` and holds until the next transaction or `enable=0`.

| `error` | Meaning |
|---|---|
| 0 | Success |
| 1 | Invalid `count` (`0`, `>16` for 1..8-bit words, or `>8` for 9..16-bit words) |
| 2 | Short frame (target CS deasserted before `count` complete words) |
| 3 | Long frame / overlength (target observed extra SCK leading edge after `count` complete words) |
| 4 | Invalid `half_period` (`< 5` in controller mode) |

Codes 5 to 7 are unused.

## Word width and byte packing

`bits_m1` (`0..15`) selects `W = bits_m1 + 1` bits per word (`1..16`):

- **1..8 bits (`bits_m1[3] == 0`)**: 1 byte per word, `count = 1..16`. TX uses
  bits `[W-1:0]` of `tx_data` (upper `8 - W` bits ignored); RX places received
  bits in `[W-1:0]` and zeros `[7:W]`.
- **9..16 bits (`bits_m1[3] == 1`)**: 2 bytes per word little-endian,
  `count = 1..8` (at most 16 bytes). Word `w` maps byte `2*w` to bits `[7:0]`
  and byte `2*w+1` to bits `[W-1:8]` in its low `W - 8` bits (upper `16 - W`
  bits ignored on TX, zeroed on RX). At word completion, `rx_valid` pulses
  byte `2*w` first and byte `2*w+1` on the next clock so `rx_index` stays
  strictly monotonic.
- `lsb=0` transfers bit `W-1` down to `0`; `lsb=1` transfers bit `0` up to
  `W-1`.

## Controller (`target=0`)

`start` is sampled while idle and ignored while `busy`. `dout_oe` is held high
while enabled in controller mode and released on `enable=0`.

- Invalid `count` (error 1) or `half_period < 5` (error 4, lower priority than
  error 1) fails cleanly in one clock with `done=1` and `busy=0`, leaving
  `cs_o=1` and `sck_o=cpol`.
- A valid transfer holds `cs_o=0` continuously across all `count` words with
  zero inter-word clock gaps:
  - CS setup before the first SCK edge: `half_period` clocks.
  - Each SCK half-cycle (high and low): `half_period` clocks (50% duty cycle,
    98.0 kHz at `half_period=255` up to 5.0 MHz at `half_period=5`).
  - CS hold after the last SCK edge: `half_period` clocks.
  - CS deselect (`cs_o=1`) before `done`: `half_period` clocks, guaranteeing
    `cs_o` is already high at the pad when `done` pulses and enforcing at least
    `half_period` clocks of CS high time between back-to-back transfers.
- **Minimum `half_period = 5` derivation**: the top-level wrapper adds 1 output
  register on `sck_o`/`cs_o`/`dout` and 2 input synchronizer flops on `di`
  (3 clocks round-trip). `agg_spi` delays its internal `di` capture by 3 clocks
  after launching each SCK sample edge (`sample_cnt = 3 -> 2 -> 1`), aligning
  sampling to the exact pad SCK sample edge and preserving the full
  `half_period * 20 ns` window for external slave clock-to-out (`t_V`) and pad
  delay. A wide word commits its low and high RX bytes at `t_sample + 3` and
  `t_sample + 4`, finishing before the next drive edge at `t_sample + 5`.
  `half_period >= 6` (4.17 MHz, as enforced by `live/transactions.py`) leaves
  additional pad/board margin.

## Peripheral (`target=1`)

`enable=1, target=1` arms the peripheral; `start` and `half_period` are ignored.

- Transfers begin only on a synchronized falling edge of `cs_i`, so enabling
  while `cs_i=0` ignores an in-flight foreign frame, and bus clocks while
  `cs_i=1` are ignored silently.
- `dout_oe` is asserted only while selected with a valid `count` and drops to
  `0` immediately on `cs_i=1` or `enable=0`.
- **External SCK rate**: from an external CS fall (CPHA=0 bit 0) or SCK drive
  edge to MISO reaching the pad takes 2–3 clocks (async sync) + 1 core flop +
  1 top output flop = 4–5 clocks (80–100 ns). External controllers should use a
  half-period of at least 6 clocks (120 ns, `<= 4.17 MHz`) for reliable setup.
- **Short frames (error 2)**: deasserting `cs_i` before `count` complete words
  emits `done=1, error=2`. Any words already completed are stored; partial
  words are discarded without pulsing `rx_valid`.
- **Long frames (error 3)**: extra SCK leading edges after `count` complete
  words drive `dout=0`, leave RX memory untouched (no wrap/overwrite), and
  report `error=3` when `cs_i` rises.
- **Invalid `count` (error 1)**: selecting the peripheral with an invalid
  `count` keeps `dout_oe=0`, emits no `rx_valid`, and reports `error=1` when
  `cs_i` rises.
- **Rapid CS rise on wide words**: if `cs_i` rises on the clock immediately
  after the final sample edge of a 9..16-bit word, `dout_oe` drops immediately
  and `T_FIN` holds `done` by one clock so the high byte finishes on `rx_valid`
  before `done` pulses.

## Verification

```
python test/run.py agg_spi
```

Standalone Verilog smoke bench:

```
iverilog -Wall -Wno-timescale -g2005 -DSELF_CHECK -o sim_build/spi-self/tb.vvp src/agg_spi.v test/agg_spi_tb.v
vvp sim_build/spi-self/tb.vvp
```

The cocotb suite (`test/test_agg_spi.py`) tests `src/agg_spi.v` through
`test/agg_spi_tb.v` (modeling 1 output register and 2 input synchronizer flops)
against independent wire-only Python peers:

- All 4 SPI modes and both bit orders in controller and peripheral roles.
- All 16 word widths (`1..16` bits) with dirty TX upper bits, little-endian
  wide-word packing, max lengths (`16` narrow / `8` wide), and monotonic
  `rx_index` checks.
- Timing checks at `half_period=5` (with slave `t_V` up to 85 ns and
  sample-edge-shifting peers) and `half_period=255`.
- Behavioral ADXL362 register transactions (ID burst read, `FILTER_CTL` /
  `POWER_CTL` write and readback, 6-byte XYZ burst read, and 16-bit LE FIFO
  read under ADXL362 datasheet timing checks).
- Controller invalid `count`/`half_period`, `start` while busy, back-to-back CS
  deselect gap, and disable abort/release.
- Peripheral short frames, overlength frames (including 16-byte wrap
  protection), invalid `count`, rapid 1-clock wide-word CS rise, shared-bus
  silence, mid-frame enable immunity, and disable abort/release.
- 16 negative-control RTL mutants in `test/targets/agg_spi.py`, each breaking
  one rule in `sim_build/spi-mut-*` and verified to fail its targeted test.
- Generic Yosys synthesis (`synth -top agg_spi; check -assert`): 0 check
  problems, 627 cells (77 flip-flops, no memories or latches); the synthesized
  netlist passes all 7 cocotb tests and the standalone Verilog self-check.

This is block-level RTL and generic synthesis evidence; it does not cover
top-level integration, routed timing or hardware.
