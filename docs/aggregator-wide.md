# Wide port · implemented interface

`src/wide_out.v` implements **output only**. Set `WIDE_CFG` bit 0 to use
ports 4–5 as dispatch lane 4. Four DDR data lines (`uo[5:4]` and `uio[5:4]`)
carry one byte per clock, up to 400 Mb/s
at 50 MHz before framing and stalls. `uo[6]` marks valid bytes; `ui[4]`
returns one credit per byte. Ports 0–3 remain programmable.

The format matches ordinary framed outputs: three header bytes, 1–32 bytes
of payload and CRC-16/CCITT-FALSE low byte first, with no padding. See
`live/agg_receive.py` for decoding and `test/test_agg.py` for pin tests.

## Historical v0 proposal — not the implemented pinout or protocol

19 December 2026. Brings the gigabit adapter's DDR technique into the
aggregator as one more port kind, so the chip can aggregate slow interfaces
into one fast parallel link, or split one fast link into slow ones.

## Why

Engine ports move at most 2 bits per clock. The fastest single port is 100
Mb/s RMII. The original `gb2` adapter moved 20 bits per clock over 10 pins
on both clock edges and routed at 50 MHz. The FPGA sustained 1.04 Gb/s with
internal peers. The aggregator can reuse the pad technique without the
engine in the data path.

## Pins

A wide port takes the pins of a gang of three ports, plus the extension.

| Wide port | Data pins | Strobe / valid | Credit |
|---|---|---|---|
| Output on ports 3-5 | uo[3], uo[4], uo[5], uio[3], uio[4], uio[5], uo[6], uio[6] · 8 bits | uio[7] valid | ui[3] credit from the receiver |
| Input on ports 3-5 | ui[3], ui[4], ui[5], uio[3], uio[4], uio[5], ui[6], uio[6] · 8 bits | uio[7] valid | uo[3] credit to the sender |

Eight data pins on both edges carry 16 bits per clock, 800 Mb/s at 50 MHz.
The three gang ports lose their engines while the wide port is enabled. The
other three ports remain programmable, so the chip offers 3 engine ports + 1
wide port.

Direction is chosen once in the host register `WIDE_CFG`. A bidirectional
wide link needs two chips or the FPGA; the 24 pins cannot carry 8 bits each
way plus a host.

## Data path

| Stage | Width | Rate | Notes |
|---|---|---|---|
| Pads | 8 pins DDR | 16 bits / clock | Same output structure as `gb2`: rise and fall registers XORed so only one operand changes per edge |
| Wide queue | 16-bit words | 1 word / clock | The three ganged SRAMs become one 768-word queue, words interleaved across macros so reads and writes never collide |
| Dispatch | one 16-bit lane | 1 word / clock | The wide port is one output (or input) slot in dispatch, granted like any other. Chunk length counts bytes, even lengths only |
| Framing | header + payload + CRC-16 | 16 bits / clock | CRC-16 two bytes per clock. Header 6 bytes (the 5-byte header plus a pad), CRC 2 bytes |

Ordinary ports still feed bytes. The wide output packs two bytes per word
from its granted chunk; dispatch already holds one flow per chunk, so a word
never mixes flows.

## Flow control

Credit per word, as in `gb2`: the receiver raises credit for each word it
can take. The chip sends a word only with credit, so backpressure never
loses data. The engine ports' chunk scheduler stays unchanged.

## Expected throughput

| Config | Limit |
|---|---|
| 5 slow inputs → wide out | Sum of the inputs, up to 800 Mb/s at the wide port |
| Wide in → 3 engine outputs | Sum of the 3 outputs (≤ 300 Mb/s with RMII) |
| Wide in → wide out | Not possible on one chip (pins); FPGA only |

## Risks

1. **Pad timing.** `gb2` closed 50 MHz in STA with the template I/O model.
   External DDR at 100 transfers per second per pin is untested off-board.
2. **Area.** gb2 added about 7,300 µm². The wide queue reuses the three
   SRAMs, so the new logic is the pad registers, packing and the 16-bit
   CRC, estimated 10,000 µm².
3. **Integration.** Dispatch gets one 16-bit lane. Single grant per clock is
   unchanged.

## Verification plan

* Pin-level cocotb: 5 UART inputs at 5 MBd plus 1 RMII input feed a wide
  output, decoded from both edges, reassembled per flow.
* Credit stall sweep: random credit gaps, no word lost or duplicated.
* Formal: wide queue interleave never collides, credit bound, pad ownership
  (wide port pins never driven by the silenced engines).
* IHP route with the wide port enabled; report pad-path setup and hold.
