# AGG17 ECO2 · Six-port programmable interface aggregator

A programmable N→M interface aggregator for the [Jane Street Protocol Emulator ASIC Competition](https://blog.janestreet.com/protocol-emulator-asic-competition/). The target is **50 MHz on 8×4 Tiny Tapeout IHP SG13CMOS5L tiles**. A host loads the programs and routes. Hardware handles wire timing, buffering, scheduling and integrity checks.

[AGG17 programming guide](docs/agg17.md) · [Register map](docs/aggregator-regs.md) · [Scheduler](docs/aggregator-alloc.md) · [AGG14c fallback](https://github.com/SafwanKamal/jane-street-asic/tree/agg14c)

## What AGG17 adds

- **Mixed-bus jobs:** Run SPI and I²C reads in either order from one 16-byte program. Trigger the job from a GPIO edge or a validated packet, without host intervention between phases.
- **Local Ethernet:** Lease two ports to a full-duplex RMII MAC. A physical link requires an external PHY. The chip handles frame checks and publishes validated payloads.
- **Result dispatch and shutdown:** Account for committed bytes during SRAM refills. A single `STOP_RX` request lets a raw or framed receiver finish at a byte boundary and drain accepted data.

## Try it without hardware

Install [uv](https://docs.astral.sh/uv/) and Icarus Verilog (`iverilog` and `vvp` on PATH). Run from the repository root:

```sh
uv run --locked python test/run.py agg_mixed
uv run --locked python test/run.py agg_mixed_reverse
uv run --locked python test/run.py agg_stop_rx
uv run --locked python test/run.py agg_transaction
uv run --locked yowasp-yosys formal/agg_transaction.ys
```

The mixed tests exercise both bus orders with digital peers. The stop tests cover raw and framed input. See `uv run --locked python test/run.py --help` for other targets. Earlier [AGG14 benchmark results](bench/README.md) describe that revision, not AGG17 silicon.

## Physical status

[AGG17 ECO2 extraction](reports/agg17-eco2-electrical.json) met the 50 MHz target at three nominal-RC corners, with worst setup/hold slack of **+1.001/+0.125 ns**. The archived run passed 23 routed functional tests, ten local Tiny Tapeout prechecks and LVS. The [partial SDF replay](reports/agg17-eco2-sdf-raw.json) covers raw receiver shutdown only.

**Not signed off or fabricated.** Strict Magic DRC still reports [222 SRAM contact markers](reports/agg17-eco2-contacts.json). A vendor comparison does not waive these findings.

The [source manifest](rtl.sha256) identifies the 12 RTL inputs and project metadata. ECO2 is a [five-buffer physical repair](eco/branches.tcl), not a different RTL mode. The [build and replay instructions](docs/agg17.md#physical-build) distinguish the initial route from the repaired layout. The original routing database and PDK are not bundled.

## License

Copyright 2026 Safwan Kamal. The AGG17 competition implementation published here is licensed under [Apache-2.0](LICENSE). See [NOTICE](NOTICE), the [Tiny Tapeout template license](LICENSES/TinyTapeout.txt), the [SRAM example license](tools/tt_sram/LICENSE) and the [AI disclosure](docs/info.md#ai-disclosure). External tools and PDKs retain their own terms.
