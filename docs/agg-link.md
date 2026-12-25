# Shared SPI and I2C link engine

`src/agg_link.v` is one sequencer for four roles: SPI and I2C, controller and
target. It replaces `agg_spi` and `agg_i2c`, which never ran at the same time.
Protocol rules, error codes and timing are those of
[agg-spi.md](agg-spi.md) and [agg-i2c.md](agg-i2c.md); this page covers only
what is shared and what differs at the ports.

## Area

Standalone mapping to `sg13cmos5l` typical cells in the pinned LibreLane
image. The pair includes the result muxes that `agg_transaction` needed.

| Design | Default `abc` | `tools/agg_area.abc` | Flip-flops |
|---|---|---|---|
| `agg_spi` + `agg_i2c` + muxes | 15677 um2 | 16447 um2 | 139 |
| `agg_link` | 9144 um2 | 10128 um2 | 71 |

The area recipe reports a longest internal path of 1.6 ns against 1.2 ns for the
pair, excluding the external TX bank, at a 20 ns clock.

These standalone synthesis numbers predate the poll-gap input. They include no
placement, clock tree, hold buffers or routing. For measured whole-chip area
including the interpreter see [agg13](agg13.md#physical-limit).

## What is shared

| Hardware | SPI | I2C |
|---|---|---|
| `cnt`, 21 bits, one period compare | half period, sample delay | SCL phases, hold, timeout |
| `col`, one end-of-word compare | bit in word | bit in byte, 8 is acknowledge |
| `n`, one length compare | word cursor | byte cursor, target register pointer |
| `store`, 16 bits by position | word, sent as one or two bytes | byte in `[7:0]`, acknowledge in `[15]` |
| `tx_byte[pos]` | data out | data or address out, arbitration, target address match |
| `clk_r`, `dat_r` | SCK active, data out | SCL low, SDA low |
| `own` | target: extra clock seen; controller: output enable | data bits are ours |
| `first` | no SCK edge yet | address byte |
| `rd`, `flag` | previous SCK, previous CS | read phase or address match, pointer byte next |
| completion port | `finish`, `code` | `finish`, `code` |

Only the I2C input filter (9 flops) and the wide-word byte flag `hi` serve one
mode. The filter and the CS history run while disabled, so enabling never
fabricates an edge or joins a frame.

## Integration

- `i2c`, `target`, `cpol` and the other mode inputs change only while
  `enable=0`. `cpol` must be stable one clock before `enable` rises.
- `rate` is the SPI half period or the I2C address in `[6:0]`. `wlen` is the SPI
  word count or the I2C write length. `sck_i` is also SCL.
- `rx_data` and `rx_index` are meaningful only with `rx_valid`. They no longer
  hold their value afterwards.
- `rx_data`, `sck_o`, `cs_o`, `dout`, `dout_oe`, `scl_low` and `sda_low` are
  decoded from flops. Register them before a pad, as `agg_transaction` does.
- In I2C mode `tx_index` is the byte being sent, not the next one, and
  `tx_data` is read during the whole byte. TX bytes must be stable while busy,
  as the legacy contract already required. A target write into the bank through
  `rx_valid` is safe.
- While disabled, `sck_o` follows `cpol` at once instead of one clock later.
  It also follows `cpol` during reset, where the old core drove 0.

### Counter reuse

`elapsed` is the internal counter. `poll_gap` takes priority over the other
count controls: it counts inter-poll idle clocks after publication. Never assert
it during a transfer or in target mode. With `poll_gap=0`, `enable=0`,
`rst_n=1` and `tick_mode=1`
it counts every clock; `tick_clear` returns it to zero and has priority. With
`enable=0` and `tick_mode=0` it is held at zero.

An idle controller also holds it at zero from the clock after `done`, so a
script that drops `enable` after a transfer starts from zero. After aborting a
transfer, or after target mode, the old count remains: pulse `tick_clear`, or
leave one clock with `tick_mode=0`.

## Failure modes

- `enable=0` or reset releases every line on the next clock, with no `done`.
- An SPI target needs every SCK level to last at least one synchronized clock.
- Changing `bits_m1`, `lsb` or lengths while busy is undefined, as before. The
  result can differ from the old cores because more state depends on them.
- Changing TX bytes while an I2C byte is being sent corrupts that byte. A
  controller can then also report a bus error.

## Verification

```
python test/run.py agg_link_compare
```

- **Lockstep.** The old pair and `agg_link` see the same random traffic: 6.6
  million clocks over four roles and four seeds each. All control, line and
  status outputs are compared on every clock, `rx_data` and `rx_index` with
  `rx_valid`, and the SPI `tx_index` while enabled. The run fails unless every
  error code of every role occurs. It includes aborts, stretching, glitches,
  cut bytes, script counting between calls and timeouts. Lockstep timeouts
  preload both counters; the legacy tests below wait the full time.
- **Legacy tests.** The 7 SPI and 15 I2C pin-level tests run unchanged on
  `agg_link` through thin shells.
- **Negative controls.** 19 one-line faults in `agg_link` are each caught.

Two further checks were run by hand and are not part of the target:

- A bounded proof with free inputs found no difference from reset for 28 clocks
  as SPI controller, 18 as SPI target, 52 as I2C controller and 36 as I2C
  target. This covers reset, enabling and the start of a frame, not whole
  transfers. It is not a full equivalence proof.
- The generic Yosys netlist passed the same lockstep for 1.7 million clocks.

This is block-level evidence. It does not cover routed timing or hardware.
