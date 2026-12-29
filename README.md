# Pair-Lane

Four programmable lanes share eight digital pads. Each lane has a 64 × 16 instruction store, a 6-bit program counter, a divider, two shift registers and two four-byte FIFOs. All state advances on one design clock. A fixed SPI mode 0 port loads programs and reads results.

![RTL interfaces](docs/rtl.png)

[Control path](docs/control.png) · [Data path](docs/datapath.png) · [UART sensor wiring](docs/uart-sensor.png) · [ISA and registers](docs/SPEC.md) · [Verification](docs/EVIDENCE.md)

## Reconfigure a running system

The [three-protocol test](test/test_live_pins.py) sends UART byte 0x5A and an I²C write to address 0x50. Mid-transfer, lane 2 takes lane 3’s pads for two SPI frames. Lane 3 pauses and resumes when the pair separates. The test checks the original UART and I²C signals against a second run without the SPI transfer, clock by clock.

This trade-off keeps the two-wire engines small. A four-wire transfer costs one independent lane. Each program fits in 64 words. TX loading requires a disabled lane. Disabled lanes can retain pad ownership, so assign disjoint pads before enabling the programs.

## Try a new waveform

The [pulse responder](docs/PROGRAMMING.md) uses the upper half of lane 3’s instruction memory. It samples an input pulse and chooses a two-tick or six-tick response without asking the host. The [test](test/test_pulse.py) checks 64 seeded request widths. Changing the threshold changes the program.

With Python 3.11 and Icarus Verilog on PATH, run from this directory.

```sh
python3 -m venv .venv
. .venv/bin/activate
python3 -m pip install -r requirements-dev.txt
export PYTHONPATH="$PWD/driver"
python3 -m pairlane list
python3 -m pairlane assemble spi-mode0
python3 -m pairlane load spi-mode0 --mock
python3 -m pairlane.timing pulse 2
python3 -m pytest -q driver/tests
bash scripts/regress.sh test_pulse test_gate_extra test_live_pins
```

The mock command prints host transactions. The final command runs the RTL simulator. No board is required.

## Build identity

[Public RTL at a6ff3c5](https://github.com/ankitrrrrrr/tt-um-pairlane/tree/a6ff3c595c87dcdbb90f1dd4e8e5fc838b2e6930) · [Official GDS and precheck](https://github.com/ankitrrrrrr/tt-um-pairlane/actions/runs/52127703941) · [Official tests](https://github.com/ankitrrrrrr/tt-um-pairlane/actions/runs/52127703986)

The production inputs match the pinned build. See the [hardening guide](docs/pd/CMOS5L.md) for reproduction steps and the [datasheet](docs/info.md) for wiring. The physical build is 8 × 4 tiles on IHP SG13CMOS5L. The [timing report](evidence/timing.rpt) gives worst setup slack +0.7143 ns and hold slack +0.0974 ns at the 60 MHz target. [Physical checks](evidence/manufacturability.rpt) passed. The extracted reports flag 12 high-fanout pins per corner and three asynchronous input synchronizer endpoints without timing constraints. The passing build is preserved.

[Host driver](driver/README.md) · [Original verification notes](docs/VERIFICATION.md) · [Apache 2.0 license](LICENSE)

## Development

Ankit Gupta used Codex for RTL and testbench development, lane programs, timing investigation, physical report review and documentation. The test sources, formal properties and reproduction commands are included. The measurements are simulation and implementation results. FPGA and silicon measurements remain pending.
