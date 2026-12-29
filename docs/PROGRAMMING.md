# Program a pulse responder

[Program](../driver/pairlane/pulse_reply.py) · [Test](../test/test_pulse.py)

Lane 3 uses P on uio[6] for requests and Q on uio[7] for replies. Start from reset with P low, pairing off, PINSEL 0x76, DIV 1 and push-pull mode. Load all 36 instructions while disabled, set PC to zero and enable the lane and global execution. The host can remain idle.

| Words | Action |
|---|---|
| 0 | Jump over the long-pulse handler |
| 1–4 | Wait for P low, drive Q high for six ticks, clear Q and rearm |
| 5–7 | Set Q direction and wait for P low then high |
| 8–31 | Hold Q low for 24 ticks |
| 32 | Sample P. If high, jump to word 1 |
| 33–35 | Drive Q high for two ticks, clear Q and rearm |

The decision comes 25 ticks after WAIT accepts a high input. A direct jump has five address bits. Putting the long handler below word 32 lets the upper half branch back without loading the PC through a register. The test uses widths of 4–20 and 30–48 clocks. It leaves a guard band around the decision and does not characterize metastability.

## Calculate timing

Supply the PC sequence actually executed. Include a repeated PC for every loop iteration and exclude stall cycles. Each instruction occupies DIV × (1 + delay) clocks, with DIV 0 treated as 1.

```sh
PYTHONPATH=driver python3 -m pairlane.timing pulse 2
PYTHONPATH=driver python3 -m pairlane.timing spi-mode0 10,11,12,14,15 --div 3
```

At 60 MHz the first path gives a 100 ns reply. The second gives a 500 ns SPI period on a continuing bit iteration. Use --hz for a different board clock.

## Replay paired SPI on FPGA

[Offline sequence](../test/replay.py) · [JSON](../replay.json) · [Simulation oracle](../test/test_qualification.py)

This sequence is a separate experiment from the pulse responder. Start from reset. Drive uio[7] high as MISO and observe the other signals with a logic analyzer. Leave uio[6] free of external output drivers. It is lane 3 P before pairing and SPI MOSI during pairing. Use a pull-up on CS if the target requires a defined idle level before configuration.

| Pins | Function |
|---|---|
| ui[0], ui[1], ui[2], uo[0] | Host SCK, MOSI, CS_n, MISO |
| uio[0], uio[2] | Independent signals with edges every 6 and 10 clocks |
| uio[4], uio[5], uio[6], uio[7] | CS_n, SCLK, MOSI, MISO |

Generate with `PYTHONPATH=driver python3 test/replay.py`. Each write lists lane, address, data and optional opcode. Opcode 1 writes a register and 3 writes an instruction. A read lists lane, address and expected reply. Pack opcode, lane, address and data into 4, 4, 8 and 16 bits respectively. Send MSB first in SPI mode 0. Keep CS low across READ and NOP. Start at 1 MHz host SCK with a 60 MHz design clock.

Wait entries specify minimum design clocks. Start marks the capture point. Stop on an ID mismatch against 0x5031. Expect two SPI frames A5 and FF at 30 clocks per bit, RX FF and one byte still queued on lane 3. Compare the edge intervals on uio[0] and uio[2] throughout both transitions. Different host speeds change total capture length. Record actual design clock, board image revision and analyzer traces. No board has been operated.
