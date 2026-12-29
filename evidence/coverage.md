# Pair-Lane verification results

126 passing RTL tests across 21 suites.

- test 2
- test_boundaries 3
- test_can_prog 2
- test_concurrency 2
- test_conditions 3
- test_corners 5
- test_decisions 6
- test_dft 6
- test_differential 10
- test_engine 3
- test_framing 2
- test_gate_extra 3
- test_i2c 8
- test_live 1
- test_live_pins 1
- test_onewire 2
- test_pulse 1
- test_qualification 15
- test_smbus 15
- test_spi 7
- test_uart 29

## Functional bins

- issued 32 / 32 missing []
- delay 32 / 32 missing []
- branch 60 / 60 missing []
- blocked 12 / 12 missing []

Bins are per lane. Issued counts accepted instructions. Delay counts the eight encoded values.
Branch counts both outcomes of seven conditional jumps and the unconditional taken case.
Blocked counts WAIT, PULL and PUSH. A hit records observation and does not prove correctness.
These four crosses do not cover all combinations of conditions and operands.

## Verilator coverage

Each point needs at least one hit. Instances are merged as emitted by Verilator.
Only the five production RTL files under tb.user_project are included.
Line points are instrumented blocks. Toggle points count directions separately.

| Source | Line | Branch | Toggle |
|---|---:|---:|---:|
| host_spi.v | 4/4 (100.0%) | 14/14 (100.0%) | 320/352 (90.9%) |
| imem.v | 4/4 (100.0%) | 4/4 (100.0%) | 2270/2270 (100.0%) |
| lane.v | 103/103 (100.0%) | 86/86 (100.0%) | 1412/1422 (99.3%) |
| pin_map.v | 2/2 (100.0%) | 20/20 (100.0%) | 183/202 (90.6%) |
| tt_um_pairlane.v | 36/36 (100.0%) | 56/56 (100.0%) | 769/988 (77.8%) |
| Total | 149/149 (100.0%) | 180/180 (100.0%) | 4954/5234 (94.7%) |
