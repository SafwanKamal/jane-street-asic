# AGG17 programmable N-to-M interface aggregator

See [AGG17 configuration](agg17.md) for the RMII endpoint, event triggers, mixed SPI/I²C jobs and graceful receiver shutdown.

## How it works

Six programmable ports share a scheduler. Each input is assigned a flow; each output has a mask of flows it can accept. A grant reserves an input and an output for one chunk. In framed mode the receiver can use the flow ID, sequence number and CRC to check and reorder chunks sent over different lanes. [AUTO](aggregator-alloc.md#automatic-selection) changes scheduling policy when eligible queues fill, without interrupting an accepted chunk.

A host connects to `ui[7]` (RX) and `uo[7]` (TX) at 1 MBd with a 50 MHz core clock. After reset, read four bytes at `0xF0` and check for `AGG1`. Older versions share this ID, so check configuration readback with the slot disabled before enabling a mode. See the [pin assignments](../info.yaml), [host client](../live/agg_host.py) and [register map](aggregator-regs.md).

The six engines run [assembled programs](../programs.py). One shared [transaction slot](agg12.md) provides native SPI and I²C, [bytecode](agg13.md) and [up to four transfer phases](agg14.md). The slot runs one transaction at a time. For a normal handover, request stop, wait for idle and release the slot before changing pin ownership.

## How to test

From the repository root, run `uv run --locked python test/run.py agg_transaction` with Icarus Verilog installed. The digital peers send requests through real RTL pins and check register reads, replies and traffic during reconfiguration. The [benchmark](../bench/README.md) adds multiport routing, throttling and corrupted-capture checks. See the [physical build status](../README.md#physical-status) before using the design.

## External hardware

Simulation requires no hardware. Physical usage requires a compatible UART host and peers appropriate to the programmed roles. Verify voltage levels and direction changes before connecting pins. Open-drain buses require external pull-ups; the core does not provide level translation or analog contention protection.

## Provenance

The interface, project metadata and test scaffold follow the [Tiny Tapeout IHP template](https://github.com/TinyTapeout/ttihp-verilog-template/tree/3b87b05b738e62103995470f655c4d218d6407fb). See [NOTICE](../NOTICE) for template and SRAM attribution.

### AI disclosure

The project owner proposed the programmable bridge, heterogeneous striping and assembler integration. On 15 December 2026, OpenAI Codex helped design the instruction format, queues and reconfiguration rules. It wrote RTL, host software, programs, formal properties, testbenches, the optional FPGA fixture, local build scripts and documentation. It also set up the Windows and WSL tools, ran simulations and physical implementation, and analyzed the results. Codex also implemented the six-engine extension, memory options and PC compiler, programmed the Nexys over volatile JTAG and checked digital captures. Codex researched peripheral workloads and implemented the response instructions, timing extension, CRC, register-bank reuse, host analysis and associated tests. AI assistance also covered AGG17 integration, testing, physical repair and release preparation. No fabricated ASIC was tested.
