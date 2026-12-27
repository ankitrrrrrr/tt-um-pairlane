## How it works

The chip is four identical lanes. Each lane runs a 64-word program
(`docs/SPEC.md` §5) that bit-bangs a serial protocol on its two pads (P/Q,
mapped to any of the eight `uio` pads), with 8-bit shift registers, X/Y
counters, a 15-bit CRC register, and 4-byte TX/RX FIFOs. Lane 2 can gang
with lane 3 for four-pad protocols such as SPI. UART, SPI (modes 0–3), I2C,
SMBus, a host-encoded CAN TX example with ACK sampling, and a 1-Wire
reset/presence example use the lane ISA. There is no CPU. The host loads programs and bytes over a
dedicated SPI port on `ui[0:2]`/`uo[0]` (mode 0, 32-bit words, ID `0x5031`)
and lanes run concurrently (e.g. UART on lane 0 while I2C runs on lane 1).

## How to test

1. Reset (`rst_n` low, then high), read ID `0x5031` over the host SPI.
2. Load a lane program with WRITE-instruction-memory words, set DIV,
   PINSEL, PINMODE, and PC while the lane is disabled, push TX bytes, then
   set global enable and the lane enable bit.
3. Pop received bytes from the lane RX register over the same host port.

Simulation: `scripts/regress.sh` runs the cocotb suites for UART, SPI, I2C,
SMBus, CAN-as-program, 1-Wire, cross-lane concurrency, a
tapeout-vs-golden differential smoke, and the DFT debug-scan suite
(SPEC §10: capture-first shadow scan on `ui[3:7]`/`uo[1]` for silicon
bring-up, gated apply, inert when the strap is 0). Python host driver,
assembler CLI, and per-protocol examples live in `driver/`.

## External hardware

- Host microcontroller (or any SPI master) for the `ui`/`uo` host port.
  SCK phase width must be at least a few `clk` cycles (see SPEC §3);
  the Python driver documents the limit.
- Wire pull-ups for open-drain protocols (I2C/SMBus/1-Wire/PS/2).
- A CAN transceiver per CAN node (the chip pins are logic-level TXD/RXD
  signals, not a differential bus interface).
- A 60 MHz clock.
