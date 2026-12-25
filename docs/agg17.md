# AGG17 programming and layout

## Mixed SPI and I²C jobs

```python
from experiments.agg17.jobs import paired_read

job = paired_read(bytes.fromhex('0b0e000000000000'), 0x4b, b'\x00', 2, skip=2)
```

This compiles a 16-byte job without accessing hardware. It reads SPI on CS0, then writes register 0 and reads two bytes over I²C. The first two SPI replies are discarded. Use `i2c_first=True, skip=0` for the reverse order. Skip removes a prefix of the combined result, not bytes in its middle. A NACK suppresses publication, but cannot undo a peripheral write.

**Electrical requirements:** UO6 is active-low CS0. UO5 controls an external active-high I²C isolation switch. Port 5 must be idle, unpaired and configured idle-low; CS0 must idle high. Provide pull-ups and isolation. Never connect push-pull SPI directly to the open-drain segment. Physical switch delays and bus recovery are not qualified by the digital tests.

`AGG1` alone does not identify this revision. Confirm `0xF4=0xA2` for the example while disabled. Set `0xEE` to 0 for normal operation, 1 for validated MAC RX commit, 2 for a synchronized UI4 rising edge or 3 for either. Confirm readback. For event mode use a repeating controller descriptor with `0xF5=0`; `0x35=1` arms the listener. `0xEF[7:5]` reports listening, one queued event and sticky coalescing. `0x35=4` stops listening. Wait for `0x36[6]` to clear before releasing the slot with `0x30=0`. Packet data cannot supply instructions.

## RMII endpoint

Use a synchronous 50 MHz reference and an external 100BASE-TX PHY configured for full duplex. RMII pins are not cable signals. Release ports 0 and 1, drain their queues, and select G1 with `PIN_CFG[0]=0x20`. Inputs `ui[0]`, `ui[1]`, `uio[0]` are CRS_DV, RXD0, RXD1; outputs `uo[0]`, `uo[1]`, `uio[1]` are TX_EN, TXD0, TXD1. Use [the host helper](../live/mac.py) or the [pin tests](../test/test_agg_mac.py). Do not enable legacy `AGG_ETH` defines.

`0x16` enables the MAC (bit 7), TX (6), RX (5) and RX flow (4:2). `0x17` reports status. Set local and peer station suffixes at `0x1E` and `0x1F` while disabled. `0x52`, `0x53`, `0x5E`, `0x5F` count good RX, good TX, rejected RX and overflow RX. The local-link protocol uses EtherType `0x88B5`, not IP. Queue 0 receives validated payloads. Output lane 1 uses the existing eligibility and weight registers. Committed result bytes count during pending refills; a grant can still split a result.

## STOP_RX

For a running byte input, write `0x08` once to `0x38+k`. Poll bit 7 for pending and bit 6 for rejection, then verify `ROLE[k] == 0`. A UART acknowledgement is not completion. The engine retires its current byte or timeout, commits complete frames and rolls back an unfinished frame. Keep downstream service enabled: a blocked queue can hold the stop indefinitely. Check final output activity separately before disabling the transmitter. This command is not for outputs or transaction-slot roles.

## Physical build

On x86-64 Linux or WSL with Git, uv, curl, dpkg-deb and Podman, run from the checkout with fresh build directories. The setup downloads the pinned toolchain and PDK. Use the default `$HOME/jane-street-asic` build root outside the checkout.

```sh
sha256sum -c rtl.sha256
bash tools/ihp.sh setup
bash tools/ihp.sh prepare agg17-eco-check
bash tools/ihp.sh route agg17-stop1-route
```

`prepare` stages inputs. `route` builds the **unrepaired control**; `build` alone does not apply ECO2. The control had six slew, two capacitance and one fanout violation. ECO2 starts from the step-47 routed checkpoint, places five buffers at legal sites and reroutes the affected branches before extraction. [Structural audit](../reports/agg17-eco2-local-layout.json) · [Electrical comparison](../reports/agg17-eco2-electrical.json).

The following replay requires the exact original control state and OpenDB hashes. A fresh build can differ, including because state files record absolute paths. If the guard rejects the checkpoint, do not bypass it or apply these site and pin lists to a different layout. A new route needs separate qualification. The final flow can report a nonzero status from strict Magic; preserve that result.

```sh
name=agg17-eco-replay
bash tools/ihp.sh prepare "$name"
bash eco/local.sh "$name"
python3 eco/local_check.py ~/jane-street-asic "$name"
bash eco/reroute.sh "$name"
# After detailed routing, check the exported layout separately:
python3 eco/local_check.py ~/jane-street-asic "$name" --routed
bash tools/ihp.sh grid "$name"
bash tools/ihp.sh check "$name"
```

The standard gate replay runs ten scenarios. The archived 23-test result also included additional trials. `tools/agg_gates.py --help` lists the selectable trials. No analog pad, PHY or fabricated device result is implied.
