# Verification and protocol limits

[Individual cases](../evidence/cases.csv) · [Code coverage](../evidence/coverage.md) · [Expression counts](../evidence/conditions.csv) · [MC/DC pairs](../evidence/pairs.csv) · [Unhit points](../evidence/unhit.csv)

The official [test job](https://github.com/ankitrrrrrr/tt-um-pairlane/actions/runs/52127703986) ran 86 RTL tests. The [build](https://github.com/ankitrrrrrr/tt-um-pairlane/actions/runs/52127703941) passed 10 precheck cases and 4 gate simulations. The expanded local suite passed 126 RTL cases, 22 functional gate cases and 24 host tests. The 22 include the original four. Only the official four ran on GitHub.

## Protocol audit

| Program | What the tests observe | Limit |
|---|---|---|
| UART | TX, RX, parity, baud sweep, framing and role changes | Simulated endpoints |
| SPI | Master modes 0–3, echo, different dividers and shift orders | Dedicated host remains mode 0 |
| I²C | Master write/read, stretch, ACK/NACK and repeated START | Target modeled in simulation |
| SMBus | Quick, byte, word, block and process call | Clock-low timeout scaled for simulation |
| Classical CAN | Decoded TX waveform, ACK and missing ACK | Host constructs CRC and stuffed frame. Frame must fit IMEM. No lane RX, arbitration or retry claim |
| 1-Wire | Reset and presence with target present or absent | No byte exchange claim |
| Pulse responder | 64 input widths, two reply durations, 36 words on lane 3 | Custom example with a threshold guard band |

There are 13 registered presets. Several are modes or speeds of the same protocol. JTAG, SWD, PS/2, MDIO and broader CAN and 1-Wire behavior in [SPEC section 8](SPEC.md) are design goals. No FPGA, USB or silicon operation is claimed.

## What the gates showed

The netlist SHA-256 is `a59493354a71538174634cb0e7dd11a4acc7dc53fd967ec30cecbb9fcd973023`. Icarus 13 used matching IHP standard-cell models with FUNCTIONAL and SIM enabled. These are zero-delay checks. Use the [extracted timing report](../evidence/timing.rpt) for slack.

| Gate suite | Passed | Check |
|---|---:|---|
| test | 2 | ID, FIFO flags and protected configuration |
| test_engine | 3 | Four lanes, collisions, reset mid-word and FIFO recovery |
| test_spi | 7 | Four modes and SPI variants |
| test_can_prog | 2 | ACK present or absent |
| test_onewire | 2 | Target present or absent |
| test_concurrency | 2 | UART and I²C overlap, ACK and NACK |
| test_gate_extra | 3 | Upper-half execution, simultaneous FIFO exchange stimulus and pairing |
| test_live_pins | 1 | UART and I²C with live four-wire SPI |

[Three-protocol test](../test/test_live_pins.py) compares two runs. UART sends 0x5A while I²C writes 0xA5 to address 0x50. The I²C divider is three times the fast-mode preset to keep both transfers active during the switch. One run adds SPI mode 0 with MOSI bytes A5 FF and MISO held high. All 10,380 sampled lower-pad data, enable and resolved I²C input values matched. Lane 3’s output was checked before and after pairing. This cannot exclude subcycle glitches.

[Additional gate checks](../test/test_gate_extra.py) run words 32–63 and check wrap to zero. The RX exchange uses a read at the second PUSH edge. [RTL](../test/test_corners.py) confirms the internal coincidence. Gates check byte order and occupancy through SPI. The memory pattern test uses internal RTL access and is excluded from gate results.

## Coverage interpretation

Verilator 5.044 hit 149/149 line points, 180/180 branch points, 4,954/5,234 toggle directions and 153/154 expression points. Counts merge repeated instances. Only production RTL is included. The Q-selection counter at pin_map.v line 62 samples after the generated loop updates ownership. Both branches ran, the [pad test](../test/test_conditions.py) passed and the independent priority proof passed. The unhit point remains counted.

The per-lane functional monitor covers eight issued opcodes, eight delays, 15 jump outcomes and three stall classes per lane. All 136 bins were observed. A second monitor observed both values of ten stall operands per lane, [80/80 observations](../evidence/stall.csv). Twelve seeded programs compare MOV operations and FIFO results with the reference model and hand-calculated results. The test assembler now rejects JMP 38, which previously truncated to 6. Tests check the actual stopped PC at word 38 and after wrap.

### Modified condition/decision coverage

The [observer](../mcdc.py) samples 38 selected compound decisions on rising clocks outside reset. A unique-cause pair differs in just one operand and reverses the decision. The observer uses internal decision signals where available and reconstructs predicates for procedural guards and pad ownership. Witnesses can span instances and tests. Source identifiers show suite, clock index and observer instance. This is a targeted analysis with 94/103 witnessed condition occurrences (91.26%). It does not establish whole-chip MC/DC.

| Missing pairs | Reason |
|---|---|
| host84, one | A qualified rising SCK cannot see a full 32-bit counter without a prior falling edge or chip-select restart. Checked by induction. |
| lane111 and lane609, two | PC writes require a disabled lane. The top-level write interlock excludes PC write and run together. |
| lane258, two | PULL and PUSH share the same blocking bit. It cannot change at just one occurrence. |
| lane330 and lane337, two | The preceding level side-set branch consumes the required alternate target when side-set is enabled. |
| lane659, one | A valid full FIFO suppresses the push request before this guard. |
| pad62, one | Equal P and Q imply the mapped P already owns or conflicts on that pad. The free-pad predicate also changes. |

No condition was removed from the denominator. The [guard proof](../verif/formal/check_guards.py) includes an intentionally invalid FIFO count of five as a negative control. Yosys found a counterexample with that invalid state. The valid-count invariant applies after reset with scan apply disabled. Scan can force invalid state. Follow the reset sequence in SPEC section 10 after debug apply.

## Reproduce

Run from the package root after following [setup](../README.md). The Verilator run uses cocotb 2.1.0. MC/DC uses Icarus 12. The formal runs used Yosys 0.71+post.

```sh
shasum -a 256 -c evidence/hashes.sha256
bash expression.sh
bash mc.sh
bash scripts/prove_pins.sh
bash proof.sh
bash memory-proof.sh
python3 verif/formal/check_pair.py
python3 verif/formal/check_guards.py
python3 mutations.py
```

The formal checks cover pin priority, pairing equations, stopped lane state, FIFO bounds, instruction reads after writes to the same and different addresses, reset and write interlocks. Six hand-selected faults triggered six assertion failures. The sample is too small for a whole-design mutation score.

For gate simulation use the pinned build's tt_submission/tt_um_pairlane.v. Set GATE_NETLIST to its absolute path and PDK_ROOT to the parent of ihp-sg13cmos5l at the [recorded version](../evidence/pdk.json). Select Icarus 13 on PATH, then run `bash gate.sh`. The runner checks the input digest. No PDK or build archive is bundled here.
