# Pair-Lane programmable protocol engine

`tt_um_pairlane` targets Tiny Tapeout IHP CMOS5L, 8×4 tiles, at 60 MHz.
Four independent lanes each execute a downloadable 64×16-bit program.
A 32-bit mode-0 SPI host port loads instructions, configuration and FIFO data.
Each lane has two mapped pads. Lane 2 can borrow lane 3's pads for four-wire SPI.
The 560-bit shadow scan chain supports bring-up and debug.

## Data path

```mermaid
flowchart LR
    H[Host SPI] --> C[Control and configuration]
    C --> M[Four 64 × 16 instruction stores]
    C <--> F[Per-lane TX and RX FIFOs]
    M --> L[Four programmable lanes]
    F <--> L
    L <--> P[Priority and pad routing]
    P <--> IO[Eight bidirectional pads]
    L <--> S[Debug shadow scan]
    C <--> S
```

## Try the programs

Use Python 3.11, Icarus Verilog, GNU Make and a C compiler toolchain.
Use Icarus 13 for CMOS5L gate simulations.

```sh
python3 -m venv .venv
source .venv/bin/activate
python -m pip install -r requirements-dev.txt
PYTHONPATH=driver python -m pairlane list
PYTHONPATH=driver python -m pairlane load spi-mode3 --mock
python -m pytest -q driver/tests
scripts/regress.sh test test_concurrency test_can_prog test_onewire
scripts/regress.sh
```

Each regression invocation creates a fresh directory under `runs/`. Each suite
gets a separate simulation, XML, log and waveform. RTL CI runs the same suites
as separate jobs. The golden implementation and retired CAN hardware are
excluded from synthesis. The standalone CAN node is a separate reference DUT.

UART, SPI, I2C and SMBus have production-top tests. `can-tx-host` uses host-side
CRC and stuffing, then a lane drives TXD and samples ACK. It requires a
transceiver and does not implement arbitration, retry or reception. Only
frames fitting 64 words can be loaded. `onewire-reset` detects presence after
a bus reset. It needs a pull-up and does not implement device commands.
Both examples assume a freshly reset lane. TX writes require a disabled lane.

## Engineering references

- [Architecture, registers, ISA and protocol targets](docs/SPEC.md)
- [Driver and assembler](driver/README.md)
- [Verification scope](docs/VERIFICATION.md)
- [CMOS5L reproduction and release gates](docs/pd/CMOS5L.md)
- [Tiny Tapeout datasheet](docs/info.md)

60 MHz is a target until routed timing passes. No current GDS baseline is
claimed here. The historical OpenLane and SG13G2 reports are obsolete.

Licensed under [Apache-2.0](LICENSE).
