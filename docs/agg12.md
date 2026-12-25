# agg12 — one shared transaction slot for six programmable ports

The earlier agg10 receiver/transmitter programs are directional. They can emit SPI-like writes or listen to a clock, but not simultaneously shift both ways or decide what to do with an I²C NACK. The new slot is a hardware assist alongside those programs. It does not convert all six engines into SPI/I²C controllers. **Select SPI or I²C, and controller or peripheral, one at a time.** The slot shares the extension pins, host descriptor, two 16-byte banks, autonomous interval timer, completion register and queue interface. The two bus sequencers are specialized. There is no CPU in the transaction loop.

Both variants target the same six SRAMs, 8×4 SG13CMOS5L tile and 20 ns period. `agg12a` uses [the compact shifter](../experiments/agg_spi_compact.v). For that variant only, copy it over `src/agg_spi.v` in an isolated snapshot before building. `agg12b` (current source) uses [the aligned SPI core](agg-spi.md), with a three-clock return sampling delay, deselect guard and wide-word flush. These are alternate implementations of **one** module, not two controllers instantiated together. Both passed the 256-case shift matrix and seven top-level tests in RTL. Gate and FPGA results are variant-specific. No result from agg9b or agg10 proves closure here. The board fixture is not the ASIC. Digital peers are not physical sensor measurements.

## Evidence and limits

- [agg10c post-route](../reports/agg10c-extracted.json): the 13-buffer change cleared slew, fanout and capacitance violations at all three corners. This is the earlier design **without** the transaction slot.
- [Compact RTL](../reports/agg12a-rtl.json): 30 passing scenarios including 10 legacy regressions. The mixed SPI + UART case delivered 234 bytes at host divider 8. [Compact functional synthesis gates](../reports/agg12a-synth-gates.json): 6/6 primary tests at divider 50 matched RTL, including nine six-byte SPI polls plus 192 UART bytes in 60 frames, no drops, all 4,368 output edges matched. Host command time changes the number of polls. The later seventh test (sensor switching) is not in this six-case result. No SDF.
- [Compact Nexys build](../reports/agg12a-nexys.json): 7,012 LUTs, 3,552 FFs, 0 route errors and 0 DRC items on the rechecked checkpoint. Internal setup and hold slack were +0.827 and +0.024 ns. Five inputs and nine outputs have no external timing constraints; this is not an external bus timing claim. The bitstream has not been loaded.
- The initial slot prototype qualified its strobe with SRAM readiness upstream of the parser. Synthesis detected combinational loops through rollback. That netlist was discarded. The tested versions inject successful result bytes after the parser instead. The original SPI testbench changed input data at a CPHA=1 sampling edge; the corrected peer changes it on the launch edge. A second control accepts a deselect guard before `done` but still rejects a mid-frame deselect. The USB checker initially compared the reflected CRC register to its non-reflected residue. The corrected checker also checks the literal address-zero vector. No such corrections were made to captured waveforms.

## Signals

The transaction slot uses `uio[6]` for SPI data out or I²C SDA and `uio[7]` for SPI SCK or I²C SCL. For SPI, `ui[6]` is always data in. The controller drives `/CS0` on `uo[6]` or `/CS1` on `uo[5]`; in peripheral mode the external `/CS` is on `ui[5]` and data out is released when deselected after input synchronization and output registration. Allow ten core clocks of select setup, hold and inter-device guard time for a peripheral. Inputs are sampled through two synchronizer flops. This is not an asynchronous zero-latency tristate. Use one controller on I²C, wired-AND pull-ups, and voltage-compatible transceivers where necessary.

Do not connect an SPI and I²C peripheral directly to shared pins at once. Select a bus electrically with a switch or other isolation. The Nexys wrapper provides this separation in the FPGA. Set chip-select idle levels high before attaching live equipment; reset defaults on the unwrapped ASIC are not safe idle levels for every device. A fixture should hold selects inactive during reset.

Both bidirectional extension owners must be unassigned (owner 7). SPI also requires the other extension owners unassigned and wide output disabled. CS1 and peripheral SPI require port 5 off and the 4/5 pair independent. A leased extension, role or configuration cannot be commandeered by competing writes. Read status before assuming a write succeeded. Transactions use the `AGG_ETH`-off physical profile; a build with optional Ethernet does not allow queue publication from this slot.

## Registers over the existing CRC-protected UART

Write configuration while disabled. Hold the I²C engine disabled for at least 16 clocks after reset. A normal UART configuration takes substantially longer. Use [the host descriptors](../live/transactions.py) rather than manually splitting the bank window.

- `30` control: bit 7 enable, 6 peripheral, 5 I²C (else SPI), 4 repeat, 3 publish received bytes, 2:0 destination **queue**. Write zero to release/abort. Release can truncate a transaction or publication; for normal operation stop polling and wait for idle first.
- `31` SPI format: bits 7:4 word width minus one, bit 3 choose CS1, 2 LSB first, 1 CPOL, 0 CPHA. I²C: bit 7 Fast-mode.
- `32` SPI half-period in 50 MHz clocks, or 7-bit I²C address. The compact controller requires at least six clocks per half, and samples the synchronized return. Allow the response setup time, board propagation and the three-clock digital round trip. The aligned controller accepts five or more clocks and samples the synchronized input three cycles after generating the sample edge. The host helper conservatively requires six in both cases. Use 25 clocks per half for the 1 MHz board demo.
- `33` SPI word count, or I²C write length. `34` I²C read length. Each direction is limited to 16 bytes. SPI uses one byte for 1–8 bits, two bytes little-endian for 9–16 bits; unused high bits are zero on RX. I²C uses repeated START for combined transfers, NACKs the last byte, and probes the address if both lengths are zero. See [I²C](agg-i2c.md) for recovery, filters and target behavior.
- `35` command: 1 start, 2 clear complete/reject/error, 4 stop automatic relaunch after the current poll. `36` status: active, running (includes publication), complete, rejected, repeating, error[2:0]. SPI errors: 1 invalid descriptor, 2 short frame, 3 overlength, 4 invalid rate on the aligned core. Read data only after completion with no error. Single-shot SPI retains all returned bytes including the command phase. `37` is the receiver index plus one, not a cumulative count for an I²C target with a wrapping pointer.
- `F4` number of leading response bytes to skip **when publishing**; `F5` additional inter-poll delay in units of 256 clocks; `F6` wrapping completion counter (includes errors); `F7` bit 0 selects the lower/upper bank half, bit 1 selects TX instead of RX on read. `F8..FF` eight-byte page, writes always go to TX. I²C target writes mirror into TX for subsequent register reads. A running target may change the page contents during a host read.

To stream, reserve an idle port with role `0xC1 | (flow << 2)` and framed input off, configure a nonzero weight and eligible output, then enable the slot with bit 3 and that port number. No wire program is required on the reserved input. Existing programs on other ports keep running. Only successful controller transactions begin publication. If SRAM cannot accept a byte, the publisher waits, retaining its index and preventing another poll. The scheduler can move the data while the host is silent. A failed transfer stops auto-polling. This is not a transaction-wide atomic dequeue or automatic retransmission. The host must not disable the slot while publication is stalled unless it intends to abort.

## Reproduction

Use Python with the project's cocotb and Icarus environment from the repository root. Each target has its own build directory; never run two copies of the same target and divider there concurrently.

```sh
python test/run.py agg_shift         # either core, both roles × four modes × both orders × widths 1..16
python test/run.py agg_spi           # aligned implementation only; includes fault injection
python test/run.py agg_i2c           # block peers and fault injection
python test/run.py agg_transaction   # actual UART, resolved pad peers, scheduler and receiver
python test/run.py agg_ls_token      # digital playback only
AGG_HOST_DIV=50 python test/run.py agg_transaction
python -m unittest discover -s test -p test_transaction_host.py
yowasp-yosys formal/agg_transaction.ys
```

The transaction tests include a five-byte SPI read with an ADXL362-style ID, two active-low selects, I²C clock stretching/repeated START/absence, both peripheral roles, conflict rejection, abort, and two systems tests. `concurrent_bridge` polls an SPI register burst and transports six-byte samples plus a simultaneous 5 MBd UART stream over one framed output. `switched_sensors` delivers a two-byte temperature sample, then a three-byte accelerometer ID, then attempts a missing I²C device. Only the five valid bytes reach the receiver. This test changes peers while disarmed, not by electrically hot-plugging the same bus. The independent decoder checks the CRC, sequence and source data at the output pins. The slot induction proof treats sequencer replies as arbitrary and checks ownership, configuration stability, rejection of unsafe roles, open-drain drive, publication gating and abort; it does not prove the wire protocols.

## Low-speed USB boundary

The ordinary wire engine can replay a **fixed** precomputed USB low-speed IN token with NRZI, bit stuffing, CRC5 and two-bit SE0 followed by J. The host compiles each token to literal runs, rounding absolute boundaries to the nearest 50 MHz clock. A UART byte triggers one program. Three cases cover 0, 1 and 2 stuffed bits. The offline decoder checks wire timing, reflected CRC5 residue (`0x06`), field values, EOP and illegal SE1 injection. This is neither an electrical USB interface nor a USB host: no device enumeration, packet reception, dynamic replies, differential front-end or VBUS. Do not attach USB wires directly to GPIO.

## Nexys 4 DDR fixture (build only)

[Wrapper](../demo/nexys_sensors.v), [constraints](../demo/nexys_sensors.xdc), [Vivado build](../demo/sensors.tcl), [host](../live/sensors.py). Run Vivado in a new scratch directory with `-mode batch -source /absolute/path/to/demo/sensors.tcl`. The optional `AGG_SENSOR_FIXTURE` boundary exposes two ownership signals only for FPGA pad isolation. Inactive accelerometer CS is forced high, temperature lines are open drain, and unrelated Pmod pins are not used. Board UART via the FTDI is the host, not an implementation of native USB. No command in the build opens a hardware target. Board identification, real transactions and external timing remain subject to separate bench authorization. No prior Field image or old wiring is part of this test.
