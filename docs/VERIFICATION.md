# Verification write-up

See the [expanded verification report](EVIDENCE.md) for the 126 RTL tests, 22 gate-level tests, coverage and limitations. The original results below document the December 26 baseline.

December 26, 2026. Run `scripts/regress.sh` for separate production-top
simulations with retained XML and waveforms. No aggregate functional coverage,
silicon validation or routed signoff is implied by these results.

## Approach

- **SPEC-first:** `docs/SPEC.md` is the conformance text. Benches check
  pads and host-visible registers against it, not against the RTL.
- **Two implementations, one spec:** the modular tapeout RTL (`src/`) is
  the chip. The monolithic model in `verif/golden/` is a verification
  reference only and is never synthesized. Protocol suites run on the
  tapeout RTL; DFT capture compares both (below).
- **Programs:** the CAN TX and 1-Wire reset builders are in `driver/pairlane`.
  Other registered builders are under `verif`. The standalone CAN reference
  node and tests of retired controller CSRs are outside the production suite.

## Local production-top evidence (December 26)

| Suite | Observed pass count |
|---|---:|
| Host reset, ID, configuration lock, FIFO errors | 2/2 |
| SPI modes 0–3 | 7/7 |
| I2C | 8/8 |
| SMBus including scaled timeout | 15/15 |
| DFT debug scan | 6/6 |
| Differential smoke | 10/10 |
| Concurrent UART + I2C, ACK and NACK | 2/2 |
| CAN host-encoded TX with ACK and missing ACK | 2/2 |
| 1-Wire reset with present and absent target | 2/2 |
| Four-lane stalls and pad priority, live reset, FIFO recovery | 3/3 |
| UART including parity, baud tables and role swap | 29/29 |

The eleven production suites passed all 86 cases. Run the 18 driver
tests separately with `python -m pytest -q driver/tests`.

AI assistance supported repository review, flow automation, new verification
cases and lane programs. Simulator logs, SAT results and physical reports
provide the evidence for each claim.

## Pin ownership proof

`scripts/prove_pins.sh` uses Yosys SAT to compare the combinational pin
mapper with a per-pad priority encoder for all binary inputs. The independent
specification picks the lowest set bit of the eight requests ordered by lane,
then P before Q. It compares drive level, output enable and both sample buses.
The proof passed on December 26. This covers `pin_map` in isolation.
The top connects the mapper's enable input to the stored mapping flags.
Disabling execution retains ownership. Tests also exercise this behavior
through host writes. Clock crossings and analog bus behavior remain outside
the proof.

The CAN test samples TXD on the ASIC top, counts stuffed bits and checks
a fixed known vector in addition to codec decoding. The encoder and decoder
share the existing CAN model library. Only the ACK level is driven on RXD.
Autonomous stuffing, arbitration and receive operation remain unverified.
The 1-Wire test checks low pulse duration, release and the returned presence
sample. It does not exercise device selection, data slots or an electrical bus.

## DFT debug scan (SPEC §10)

Purpose: silicon bring-up observability. After silicon arrives, a frozen
lane state can be captured and read out pin-by-pin instead of probing
internal flops that pads cannot reach. It is a debug aid only — no ATPG
coverage or BIST claim is made, and neither Tiny Tapeout nor Jane Street
requires one.

Design: 560-bit shadow chain (global + per-lane config CSRs + per-lane
executor state; instruction/FIFO memories excluded, pointers scanned).
Single generated source (`scripts/gen_dft_chain.py` →
`src/dft_params.vh` + `docs/dft_chain_map.md`) included by both the
tapeout RTL and the golden model, so the maps cannot diverge.

Evidence (`test/test_dft.py`, 6/6):

- Generated-compare gate: checked-in header/map match the generator.
- Reset capture equals SPEC §2 values in both models (the only 1 bits are
  the four DIV=1 fields and tapeout div_cnt=1, pinning chain length and
  field positions).
- Live capture after known program steps (SET P high, TX FIFO pushes,
  DIV/PINSEL config): tapeout == golden bit-for-bit outside `div_cnt`
  (count-down vs count-up representation, SPEC §10).
- Apply positive (latched DFT): config CSR writes still work, PC write
  ignored while frozen, shifted-in PC/X/level force live state and are
  host-readable.
- Apply negative: APPLY with a lane + global enabled is refused in RTL;
  live state is byte-identical before/after.
- Strap-off regression: DFT pins inert, `uo_out[1]` stays 0, host ID and
  config state intact — plus the full protocol suites above passing with
  the strap at 0.

Routed timing and physical validation require separate evidence.
