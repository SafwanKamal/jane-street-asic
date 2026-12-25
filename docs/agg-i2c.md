# Aggregator I2C engine

`src/agg_i2c.v` is a single-controller I2C master and an addressable 16-byte
register-file target. It holds no byte memory. One byte engine, clocked by the
filtered bus, serves both roles.

## Integration

- Clock is 50 MHz. `scl_i` and `sda_i` must already be synchronized (two flops).
  `scl_low` and `sda_low` are registered and mean "pull low"; 0 releases the
  line. One further output register is allowed for. Nothing drives a line high.
- `enable=0` acts like reset: it aborts without `done`, releases both lines and
  clears the target pointer. The input filters keep running, so keep
  `enable=0` for at least 16 clocks after reset.
- Hold `target`, `fast`, `address`, `wlen`, `rlen` and the TX bytes stable while
  enabled as a target or while `busy`. They are not latched. Change `target`
  only with `enable=0`.
- `tx_data` must follow `tx_index` combinationally. Store `rx_data` at
  `rx_index` in the clock where `rx_valid=1`. The index moves in the next clock.
- `done` is one clock wide and rises as `busy` falls. `error` is valid with
  `done` and stays until the next controller `start`, target result or
  `enable=0`.

| `error` | Meaning |
|---|---|
| 0 | Success |
| 1 | Address not acknowledged |
| 2 | Written byte not acknowledged |
| 3 | SCL held low for 26.2 ms |
| 4 | Bus fault: a line does not follow, SDA stuck low, or (target) START/STOP inside a byte |

Codes 5 to 7 are unused.

## Controller

`start` is accepted while idle and ignored while `busy` or in target mode.

- `wlen` bytes (0 to 16) are written, then `rlen` bytes (0 to 16) are read after
  a repeated START. With `wlen=0` the read starts directly. Both zero is an
  address probe with the write bit. Lengths above 16 are not checked; the
  4-bit index wraps.
- The last read byte is NACKed. Every NACK from the target ends in STOP.
- SCL is released and then observed, so stretching works in every bit.
- If SDA is low before the first START, up to nine attempts of one SCL pulse plus
  STOP free the bus, and the transfer then runs normally. Nine failures give
  error 4. A target cut off in the middle of a read is recovered the same way.
- After error 3 or 4 both lines are released, with no STOP if the bus cannot
  carry one. The next `start` recovers the bus.
- There is no multi-controller arbitration. A lost data bit is error 4.

## Target

`enable=1, target=1` is enough; `start` is not used.

- The low four bits of the first written byte set the pointer. Later bytes are
  strobed on `rx_valid` at the pointer. Reads take `tx_data` at the pointer.
  Both advance it modulo 16.
- The wrapper must mirror each received byte into the TX bank to make written
  registers readable.
- The pointer survives STOP, so a read without a pointer write continues.
- `busy` rises when the address matches. `done` comes at STOP, or when a
  repeated START selects another address. A repeated START to this address
  continues the same transaction. Unmatched addresses, including general call
  (unless `address` is 0), cause no ACK, `busy`, `done` or store.
- An incomplete byte is never stored. The target never stretches SCL.

## Timing

SCL is accepted after 4 equal samples and SDA after 8, which rejects 50 ns
spikes. The longer SDA delay keeps a data change near SCL falling from looking
like START or STOP.

With 1 ns rise time the bench measures an SCL period of 2520 ns (397 kHz) and
10040 ns (99.6 kHz). Rise time adds to the period, because the high phase is
counted from the observed edge. SDA changes 300 to 900 ns after SCL falls.

## Verification

```
python test/run.py agg_i2c
```

The Python peers see only the bus wires, through one output register, two input
flops and a rise-time model. The 15 tests check every controller interval against
the I2C Standard-mode and Fast-mode minimums, and drive the target at those
minimums. They cover random transfers, NACKs, stretching, timeout, bus faults,
recovery, spikes, aborts, address rejection, pointer wrap and broken bytes.

Sixteen negative controls each break one rule in a scratch copy of the RTL. The
target fails unless the named test catches each one.

This is block-level RTL evidence. It does not cover the top-level integration,
routed timing or hardware.
