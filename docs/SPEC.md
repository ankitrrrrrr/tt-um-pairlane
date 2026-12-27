# SPEC: pair-lane protocol engine

> Implementation status, December 26. CAN requirements below are targets. The current demo implements host-encoded TX and lane ACK sampling only. See VERIFICATION.md for scope.

Locked spec. Point bench chats at this file. UART, SPI, I2C, SMBus, and Classic CAN 2.0A transactions are programs loaded into the lane engine. CAN uses only the backward-compatible lane enhancements in sections 5.8 and 5.11 (CRC register, 64-word program memory, INC/XOR helpers, MOV-to-PC); there is no dedicated CAN block. A bench fails the design if the pads disagree with this text.

## 1. What the chip is

A Tiny Tapeout IHP top, `tiles: 8x4`, one clock, active-low reset.

Ports:

- `clk`
- `rst_n`
- `ena` (ignored; the design is selected by being powered)
- `ui_in[7:0]` dedicated inputs
- `uo_out[7:0]` dedicated outputs
- `uio_in[7:0]`, `uio_out[7:0]`, `uio_oe[7:0]` bidirectional pads

Four lanes, numbered 0–3. Each lane has its own program memory (64 words), program counter, 8-bit shift registers, X, Y, a 15-bit CRC register (section 5.11), and two TX/RX byte FIFOs. Each lane has two local pins, P and Q. A pad map connects those pins to the eight `uio` pads. All eight `uio` pads are lane pads; none is reserved for a protocol block.

There is no UART, SPI-protocol, I2C, SMBus, or CAN hardware block. Those protocols use lane programs. CAN bit stuffing, CRC-15, ACK timing, and frame checks are program logic plus the section 5.11 CRC register. There is no CPU on the die. The demo-board microcontroller is the host.

## 2. Reset

`rst_n` low clears every flop the host can observe:

- All four instruction memories read as 0.
- Every lane PC is 0, X and Y are 0, OSR and ISR are 0, shift count is 0.
- TX and RX FIFOs are empty.
- Every lane is disabled. Global enable is 0.
- Every lane CRC register is 0 and its CRC step mask is 0 (section 5.11).
- Every pad is unmapped, level 0, direction input, push-pull. `uio_oe` is 0 and `uio_out` is 0. The pad is released.
- A lane whose `PINSEL` (`0x12`) has not been written since reset is unmapped and does not participate in pad ownership arbitration; it cannot claim a `uio` pad. Once `PINSEL` is written, that lane owns its mapped pads (even if temporarily disabled to reload `PC`, `imem`, or TX FIFO) until `PINSEL` is changed or reset. While `gang_next` is set and lane 2 is enabled, lane 3's mapped P/Q pads operate as lane 2's R/S pads even though lane 3's executor is disabled.
- Sticky FIFO error bits are 0.
- The DFT shadow chain (section 10) reads 0 and the latched DFT mode is 0. The strap value on `ui_in[7]` at the first `clk` after `rst_n` rises is sampled into the latched DFT mode (section 10).

After `rst_n` rises, the chip stays idle until the host loads a program and sets enable. Reset does not idle-high a UART TX. The program must `SET` that pin high before the first start bit.

Writes to a lane's memory or CSR while that lane is enabled have no effect, except clearing the lane enable bit and clearing global enable.

## 3. Host port

The host uses dedicated pins so all eight `uio` pads stay free for protocols.

- `ui_in[0]` SCK, idle low
- `ui_in[1]` MOSI
- `ui_in[2]` CS_n, idle high
- `uo_out[0]` MISO
- `uo_out[7:2]` read 0
- `ui_in[7:3]` DFT debug-scan pins (section 10): `[3]` capture, `[4]` shift enable, `[5]` scan in, `[6]` apply, `[7]` DFT strap. All must be driven 0 in normal operation; with the strap 0 and DFT never latched, `uo_out[1]` reads 0 and the DFT pins have no effect.
- `uo_out[1]` DFT scan out while DFT is active (section 10), otherwise 0

SPI mode 0. CS_n low frames one or more 32-bit words, MSB first. MOSI is sampled on the rising SCK edge. MISO changes on the falling SCK edge. Words may be back-to-back while CS_n stays low.

Word on MOSI:

- `[31:28]` opcode
- `[27:24]` lane (0–3)
- `[23:16]` address
- `[15:0]` write data

Opcodes:

- `0x0` NOP
- `0x1` WRITE register
- `0x2` READ register
- `0x3` WRITE instruction memory. Address is the word index 0–63. Data `[15:0]` is the instruction. Lane selects the bank.

MISO during a word returns the result of the previous word. The first word after CS_n falls returns 0. A READ result is `{8'h00, address, rdata[15:0]}`. A WRITE or NOP result is 0. CS_n rising does not clear the "previous result" until the next falling CS_n, which presents 0 on the first word.

Instruction-memory reads for lanes use the memory contents of the previous clock. A host write is visible to the lane on the following rising `clk`.

## 4. Registers

Address is 8 bits. Lane in the host word selects the bank for per-lane registers. Global registers ignore the lane field.

Global:

- `0x00` ID, read-only, `0x5031`
- `0x01` CTRL. Bit 0 is global enable. Reset 0.
- `0x02` STATUS. Bits `[3:0]` are lane stall. Bits `[7:4]` are lane enabled and global-enabled. Bits `[11:8]` are TX FIFO empty. Bits `[15:12]` are RX FIFO nonempty.
- `0x03` ROLEMAP, read-only. Lane 0 in `[1:0]`, lane 1 in `[3:2]`, lane 2 in `[5:4]`, lane 3 in `[7:6]`. Same encoding as `ROLE`. A write to this address does nothing.
- `0x20`–`0x30` are removed. They belonged to the former dedicated CAN block, which no longer exists. Reads return 0 and writes do nothing. CAN frames are lane programs (section 8) using the host CSRs `0x10`–`0x18` only.

Per lane:

- `0x10` LCTRL. Bit 0 lane enable. Bit 1 `gang_next`, legal only on lane 2; ignored on other lanes. Bit 2 `shift_dir`, 0 means LSB first, 1 means MSB first. Reset 0.
- `0x11` DIV. Unsigned 16-bit. A value of 0 is stored as 1. The lane issues one tick every DIV clocks of `clk`. DIV 1 is full rate.
- `0x12` PINSEL. Bits `[2:0]` are the `uio` index for P. Bits `[6:4]` are the index for Q. Bit 3 and bit 7 are 0.
- `0x13` PINMODE. Bit 0 is P open-drain. Bit 1 is Q open-drain. 0 means push-pull. When ganged, lane 2 bits `[3:2]` are open-drain for R and S.
- `0x14` PC. Bits `[5:0]`, the address of the next instruction (superset of the former `[4:0]`; values 0–31 behave as before). Writable only while the lane is disabled.
- `0x15` TX. A write pushes `wdata[7:0]` into the TX FIFO. A read returns the current TX count in `[3:0]` and does not pop.
- `0x16` RX. A read pops one byte into `[7:0]`. A write is ignored.
- `0x17` FSTAT. Bits `[3:0]` TX count (0–4). Bits `[7:4]` RX count. Bit 8 TX overflow sticky. Bit 9 RX underflow sticky. Bit 10 TX full. Bit 11 RX empty. Writing 1 to bit 8 or bit 9 clears that sticky bit.
- `0x18` ROLE. Bits `[1:0]`, written only while that lane is disabled: `0` unset, `1` master, `2` slave. Reset 0. A write while the lane is enabled does nothing. ROLE is a host label, not the UART direction. Who drives TX and who samples RX is the program and `PINSEL`. There is no UART mode bit. 8N1, 8E1, and 8O1 stay programs. Writing ROLE does not change `uio_oe` or the frame.

TX FIFO and RX FIFO are 4 entries of 8 bits. A push into a full TX FIFO is dropped and sets overflow. A pop from an empty RX FIFO returns 0 and sets underflow.

Two lanes selecting the same `uio` index: the lower lane number keeps the pad. The other pin reads 0 and its drive is ignored. P and Q of the same lane must be different indices. If they are equal, Q is unmapped.

No pad is reserved for CAN. A CAN program maps a lane pin (push-pull unless the transceiver interface needs otherwise) onto any `uio` pad and drives/reads it like any other protocol pin. The ASIC pins are logic-level transceiver signals, not a differential CAN bus interface.

CAN as a program supports Classic CAN 2.0A standard data frames: 11-bit identifiers, DLC 0–8, CRC-15 via the section 5.11 register, in-program bit stuffing, ACK sampling (TX) / ACK driving (RX), and receive CRC checking by residue. At 60 MHz `clk`, 1 Mbit/s is 60 `clk` cycles per bit (for example lane DIV 10 with 6 ticks per bit). Extended identifiers, remote frames, multi-node arbitration beyond detecting a lost arbitration bit mid-frame, active error frames, and automatic retransmission are program/host policy, not silicon blocks.

## 5. Instruction word

16 bits. Each lane has 64 words. The lane fetches `imem[PC]` on a tick.

- `[15:13]` opcode
- `[12]` side enable
- `[11]` side target. 0 means Q level. 1 means Q direction (1 drives, 0 is input). Ignored in open-drain mode.
- `[10:8]` delay, 0 to 7 extra lane-ticks after the opcode, during which pins hold
- `[7:5]` field A
- `[4:0]` field B

Opcodes:

- `000` JMP
- `001` WAIT
- `010` IN
- `011` OUT
- `100` SET
- `101` MOV
- `110` PULL
- `111` PUSH

Side-set, when enabled, updates Q on the tick the instruction starts, before the opcode. If the opcode also writes Q, the opcode's value is the one that remains.

### 5.1 Tick

A lane ticks when global enable and lane enable are set, DIV has elapsed, and the lane is not stalled. On a stall tick the PC does not change, the delay does not decrease, and other lanes still run.

Order on a non-stall tick:

1. Apply side-set.
2. Do the opcode.
3. If delay remains, hold the pins and spend the next delay ticks doing nothing else.
4. Then take the next PC. JMP-taken uses `{1'b0, field B}` as the next PC (targets 0–31, unchanged). MOV-to-PC (section 5.8) uses the full 6-bit value, reaching words 32–63. Every other opcode, and a JMP not taken, uses PC+1 modulo 64.

WAIT stalls in step 2 until its condition is true. The delay starts only after the condition becomes true. The cycle the condition is true is the opcode cycle, not a delay cycle.

### 5.2 JMP

Field B is the target address. Field A is the condition:

- `000` always
- `001` X == 0
- `010` decrement X, taken if X was nonzero before the decrement
- `011` same for Y
- `100` pin P reads 1
- `101` pin Q reads 1
- `110` OSR count != 0
- `111` ISR count != 0

A pin read uses `uio_in` of the mapped pad, not the value the lane is driving.

### 5.3 WAIT

Field A:

- `000` P == 0
- `001` P == 1
- `010` Q == 0
- `011` Q == 1
- `100` R == 0, `101` R == 1, `110` S == 0, `111` S == 1

R and S exist only while gang is on. When gang is on, R reads Lane 3's P pad (`uio_in` at Lane 3's PINSEL P index) and S reads Lane 3's Q pad (`uio_in` at Lane 3's PINSEL Q index). When gang is off, conditions `100`–`111` stall forever. Field B is ignored.

### 5.4 Shift direction

`shift_dir` 0, LSB first. OUT drives OSR[0], then OSR becomes `{1'b0, OSR[7:1]}`. IN does ISR becomes `{pin, ISR[7:1]}`. After eight LSB-first INs the first bit received is ISR[0].

`shift_dir` 1, MSB first. OUT drives OSR[7], then OSR becomes `{OSR[6:0], 1'b0}`. IN does ISR becomes `{ISR[6:0], pin}`. After eight MSB-first INs the first bit received is ISR[7].

OSR count and ISR count start at 0 after reset. `PULL` and `MOV OSR` set both OSR count and ISR count to 8; `MOV ISR` sets ISR count to 8; `PUSH` clears ISR count to 0. Each `OUT` bit decreases OSR count by one, and each `IN` bit decreases ISR count by one; counts stay at 0 instead of wrapping.

### 5.5 IN

Field A picks the pin: `000` P, `001` Q, `010` R, `011` S. Any other field A acts as P. Field B `[2:0]` is the bit count. 0 means 8. The pin is sampled once. That one bit is shifted in `count` times. When gang is on, R samples Lane 3's P pad (`uio_in` at Lane 3's PINSEL P index) and S samples Lane 3's Q pad (`uio_in` at Lane 3's PINSEL Q index). R and S sample 0 when gang is off.

### 5.6 OUT

Field A picks the destination:

- `000` P level
- `001` Q level
- `010` R level. When gang is on, writes Lane 3's P pad level (`uio_out`/`uio_oe` at Lane 3's PINSEL P index; output driven when ganged, open-drain per lane 2 PINMODE bit 2).
- `011` S level. When gang is on, writes Lane 3's Q pad level (`uio_out`/`uio_oe` at Lane 3's PINSEL Q index; open-drain per lane 2 PINMODE bit 3, input in push-pull).
- `100` X. The shifted-out bits replace X from the low end. X is 8 bits.
- `101` Y, same
- `110` and `111` are P level

Field B `[2:0]` is the bit count. 0 means 8. OUT of N bits shifts N times in that one tick, and the pin level at the end of the tick is the last bit shifted out. Programs that need a pin waveform bit by bit use count 1.

### 5.7 SET

Field A is the destination. Field B `[0]` is the data bit, except `100`, which uses field B `[1:0]`.

- `000` P level
- `001` P direction
- `010` Q level
- `011` Q direction
- `100` P level = field B[0], Q level = field B[1]
- `101` R level. When gang is on, sets Lane 3's P pad level (`uio_oe` = 1 in push-pull at Lane 3's PINSEL P index, open-drain per lane 2 PINMODE bit 2).
- `110` S level. When gang is on, sets Lane 3's Q pad level (open-drain per lane 2 PINMODE bit 3; input in push-pull).
- `111` R level = field B[0], S level = field B[1]

`gang_next = 1` (with lane 2 enabled) forces R to output direction on Lane 3's P pad (push-pull, open-drain per lane 2 PINMODE bit 2), while S remains an input in push-pull. Direction 1 means push-pull drive. Direction 0 means released. Open-drain ignores SET direction.

### 5.8 MOV

Field A is the destination. Field B `[2:0]` is the source and field B `[4:3]` is an extension selector (0 in every pre-existing program; the base encodings below are unchanged).

Base sources (field B `[4:3]` = `00`, or `[4:3]` = `10`/`11`):

- `000` OSR, `001` ISR, `010` X, `011` Y
- `100` pins: `{6'b0, Q, P}` sampled from `uio_in`
- `101` INC: old destination register value + 1 (8-bit wrap). The destination field selects which register is incremented, so this is how a program increments the run counter it is keeping.
- `110` XOR_P: old destination register value XOR `{7'b0, P}`, P sampled from `uio_in`. Flips bit 0 exactly when the pin differs from the bit the destination was holding, which is how a program tracks the previous bit.
- `111` ZERO: `8'h00`.

Extension sources (field B `[4:3]` = `01`):

- `000` CRC_TOP8: `crc[14:7]`
- `001` CRC_BOT7: `{1'b0, crc[6:0]}`
- `010` CRC_LO8: `crc[7:0]`
- `011` ZERO: `8'h00`
- `100` XOR_Q: old destination register value XOR `{7'b0, Q}`
- `101`–`111`: same as the base sources above.

Destinations (field A):

- `000` OSR, `001` ISR, `010` X, `011` Y
- `100` pins: P level from bit 0, Q level from bit 1
- `101` CRC_LO: `crc[7:0]` = source (`crc[14:8]` unchanged), except when field B `[4:3]` = `01`, where `101` is PC: the next PC (`pending PC`, so section 5.1 delay ticks apply) is source `[5:0]`. This is the long-jump path to words 32–63.
- `110` CRC_HI: `crc[14:8]` = source `[6:0]`
- `111` CRC_CTL: CRC step-mask control (section 5.11), selected by field B `[4:3]`: `00` mask = source `[0]`, and if source `[1]` is 1 also `crc = 0`; `01` `crc = 0` and mask = 1; `10` mask = 1 (`crc` preserved); `11` mask = 0 (`crc` preserved).

INC and XOR sources read the destination's old value: OSR/ISR/X/Y read that register, pins reads `{6'b0, Q level, P level}`, CRC_LO reads `crc[7:0]`, CRC_HI reads `{1'b0, crc[14:8]}`, CRC_CTL reads `{7'b0, crc_mask}`, and PC (destination `101` with extension `01`) reads `{10'b0, PC[5:0]}`.

MOV into OSR sets both OSR count and ISR count to 8; MOV into ISR sets ISR count to 8. MOV into X, Y, pins, CRC, or PC does not change counts. Every destination above is defined; a pre-existing program only uses destinations `000`–`011` with extension `00` (and at most source `100`), so its behaviour is bit-identical.

### 5.9 PULL

If the TX FIFO is nonempty, the front byte is popped into OSR and OSR/ISR counts become 8. If the FIFO is empty and field B[0] is 1, the lane stalls. If the FIFO is empty and field B[0] is 0, OSR becomes X and OSR/ISR counts become 8. Field B[1] unused.

### 5.10 PUSH

The byte written to the RX FIFO is ISR. Then ISR becomes 0 and ISR count becomes 0. If the RX FIFO is full and field B[0] is 1, the lane stalls and ISR is kept. If the FIFO is full and field B[0] is 0, the byte is dropped and ISR still clears.

### 5.11 CRC register

Each lane has a 15-bit CRC/LFSR register and a 1-bit step mask. Reset clears both. The step function is the CAN CRC-15 step (polynomial `15'h4599`): `fb = crc[14] ^ bit; crc = {crc[13:0], 1'b0} ^ (fb ? 15'h4599 : 15'h0)`.

When the mask is 1, the register steps once per shifted bit: once for each bit an IN shifts in (with the sampled pin bit), and once for each bit an OUT to a pin destination (`000` P, `001` Q, `010` R, `011` S, `110` P, `111` P) shifts out (with that bit, in shift order). OUT to X or Y does not step the register. No other opcode steps it. When the mask is 0, IN and OUT leave it unchanged.

The mask is program-controllable only through MOV CRC_CTL (section 5.8). A program masks off around bits that must not enter the CRC — CAN stuff bits, the ACK slot, and EOF — either with CRC_CTL mask-off/mask-on instructions or by testing the pin (JMP/WAIT) instead of IN/OUT for those bits.

After the mask-on bits of a received CAN frame, stepping over the received CRC bits as well leaves a residue of 0 exactly when the received CRC was correct; a CAN RX program reads CRC_TOP8/CRC_BOT7 (section 5.8) and pushes an error status instead of ACKing when the residue is non-zero. A CAN TX program reads CRC_TOP8 then CRC_BOT7 into OSR and shifts them out with the mask off, stuffing in program logic.

## 6. Gang

Lane 2's `gang_next` bit, while lane 2 is enabled, disables lane 3's executor. Lane 3's PC, X, Y, OSR, ISR, and FIFOs hold. Lane 2's instruction reads and writes two extra pins:

- R is lane 3's P pad (lane 3's PINSEL P index, open-drain per lane 2's PINMODE bit 2). Lane 2 drives R as a push-pull output (`uio_oe` = 1) when `gang_next = 1` and lane 2 is enabled.
- S is lane 3's Q pad (lane 3's PINSEL Q index, open-drain per lane 2's PINMODE bit 3). Lane 2 reads S as an input (in push-pull, `uio_oe` stays 0).

SPI and JTAG use this. One program, one shifter, four pads. Suggested map, not required by the silicon: P is CS, Q is SCLK, R is MOSI, S is MISO. Modes 0–3 are which edge the program samples, not a register.

Lane 3's memory is not read while gang is on. Clearing `gang_next` on a tick boundary (only while lane 2 is disabled) gives lane 3 its executor back.

## 7. Pad electrical

On each `uio` pad the map has selected:

Push-pull, direction 1: `uio_out` is the level, `uio_oe` is 1.

Push-pull, direction 0: `uio_oe` is 0, `uio_out` is 0.

Open-drain: `uio_out` is 0. Level 0 sets `uio_oe` to 1 (pull down). Level 1 sets `uio_oe` to 0 (release). The external pull-up makes the high. The lane reads `uio_in`.

Unmapped pad: `uio_oe` 0, `uio_out` 0.

A bench that checks I2C, SMBus, PS/2, or 1-Wire must model the pad as a wire with a pull-up. Driving a strong 1 from the bench onto that wire is a bench error. A CAN bench models the transceiver bus as wired-AND (dominant 0 wins) between the DUT pin and the bench/reference node.

## 8. Programs the engine must be able to run

These waveforms are programs delivered as 64 words or fewer per lane, plus FIFO bytes from the host. The silicon is conformant only if some program on this ISA produces each waveform. A bench may supply the program. If it supplies its own, the program must use only the encodings in this spec.

Required waveforms:

- UART, 8N1, LSB first, idle high, at 9600 and at 115200 from a 60 MHz `clk` using DIV and delay. TX and RX. RX sampled at mid-bit. A low stop bit is visible to the program as a failed pin test, not as a silicon status bit.
- SPI master, modes 0, 1, 2 and 3, 8-bit MSB first, CS low around the frame. MISO is sampled by IN. No fixed frequency.
- I2C master at 100 kHz and 400 kHz, 7-bit address, open-drain. START, STOP, repeated START. SDA changes only while SCL is low, except START and STOP. Ninth bit ACK is low, NACK is released. On a read the master NACKs the last byte. If the bench holds SCL low, WAIT does not finish until SCL is high.
- SMBus master at 100 kHz on the same open-drain pair, as a different program: Quick, Byte, Word, Process Call, Block read, Block write. Process Call uses repeated START. Last read byte is NACK. One program computes PEC in the host and shifts the CRC byte. Clock-low longer than 35 ms must end with both pins released. A bench may shorten 35 ms only by loading a smaller DIV-scaled program that the spec's example names as the scaled timeout program.
- JTAG master on a gang of four pads. TMS and TDI change on falling TCK. BYPASS shifts TDI to TDO delayed by one TCK.
- SWD on two pads. At least 50 clocks of line reset with SWDIO high, then one read packet and one write packet. The program releases SWDIO for turnaround and for the target's ACK and data.
- PS/2 device-to-host, open-drain, 11 bits LSB first, odd parity, clock between 10 and 16.7 kHz. If the bench holds clock low, the program sends no bits.
- Classic CAN 2.0A standard data frame at 1 Mbit/s (60 `clk` cycles per bit at 60 MHz; e.g. DIV 10, 6 ticks per bit) on one lane pin mapped to a `uio` pad through an external transceiver, dominant 0, recessive 1. TX is a lane program: SOF, 11-bit ID, RTR/IDE/r0 = 0, DLC 0–8, data, in-program stuffing after 5 equal bits, CRC-15 from the section 5.11 register (stuff bits masked off), CRC delimiter, ACK-slot sampling, EOF, and mid-bit arbitration-loss detection (driving recessive while the pin reads dominant aborts the frame). RX is a lane program: SOF hunt, mid-bit sampling, destuffing in program logic, CRC-15 by residue (mask kept on over the received CRC bits; non-zero residue is an error and the frame is not ACKed), ACK-slot driving when the CRC is correct, and received ID/DLC/data pushed to the RX FIFO.
- MDIO clause 22, one read and one write, MDC at or under 2.5 MHz. The program releases MDIO on a read turnaround.
- 1-Wire master on one open-drain pad: reset low at least 480 µs, accept presence, write one byte, read one byte.

Concurrent programs are a plus. The silicon allows them when the pad map gives each lane its own pads. UART on lane 0 and I2C on lane 1 at the same time is the case a bench should try. SPI gang uses lanes 2 and 3, so those two are one program while 0 and 1 run others.

Slave SPI, slave I2C, USB, and Ethernet are outside this spec. The only on-die CRC is the per-lane register in section 5.11.

## 9. Clock

Functional `clk` is 60 MHz in the bench, which is the demo-board clock. DIV produces every slower bit time as an integer number of `clk` cycles. The spec does not require a fractional divider.

Pad delay through the Tiny Tapeout mux is outside this spec. RTL benches connect `uio_out`/`uio_oe` to `uio_in` with zero delay plus the pull-up model. The hardening target is 60 MHz (`CLOCK_PERIOD` 16.666 ns in the TT flow). Closure at 60 MHz must be proven by routed STA on the built GDS; until that gate passes it is a target, not a claimed result.

## 10. DFT debug scan

A capture-first shadow scan for silicon bring-up debug. It is a debug aid, not a production test claim: there is no ATPG coverage, no BIST, and no Tiny Tapeout or Jane Street requirement it satisfies. `docs/dft_chain_map.md` is the generated bit map; `scripts/gen_dft_chain.py` is its single source (`src/dft_params.vh` is generated from the same list and included by both the tapeout RTL and `verif/golden/tt_um_pair_lane.v`, so the two chain maps are identical by construction).

Pins (no new pins; host SPI on `ui_in[0:2]`/`uo_out[0]` is untouched):

- `ui_in[7]` DFT strap. Must be driven 0 in all normal operation; demo-board and FPGA drivers must never assert it except through explicit DFT commands.
- `ui_in[3]` CAPTURE strobe, `ui_in[4]` SHIFT_EN, `ui_in[5]` SCAN_IN, `ui_in[6]` APPLY strobe, `uo_out[1]` SCAN_OUT.

Mode entry and freeze:

- At reset release the strap is sampled once into a latched DFT mode. While latched (until the next reset), DFT is active.
- DFT is also active combinationally whenever `ui_in[7]` is 1, so a running chip can be frozen for a live capture by raising the strap without a reset; lowering it resumes execution with live state untouched.
- While DFT is active, lane execution is frozen: every executor flop holds its value, including the divider counter. Capture is non-destructive — shadow copy only — so a frozen live state can be captured, shifted out, and resumed.
- While DFT is active, host writes to executor/FIFO/instruction-memory state (`imem`, PC, TX push, RX pop, FIFO sticky clears) are ignored. Config CSR writes still work, including global enable and lane `LCTRL`, so lanes can be disabled for apply. Host reads still work; an RX read in DFT mode returns the FIFO head without popping.
- The DFT control pins are sampled directly on `clk` (no synchronizer): hold each strobe for at least one full `clk` cycle with setup/hold met, assert one control pin at a time, and do not pulse APPLY during a host SPI word.

Capture and shift:

- CAPTURE (one `clk`) parallel-loads the shadow chain from the live flops. SHIFT_EN advances the chain one bit per `clk` high, shifting `ui_in[5]` into bit 0. `uo_out[1]` is the chain MSB combinationally from the shadow register, so after a capture the first bit out is chain bit `DFT_W-1` (559), then bit 558, down to bit 0 (`global_en`). The chain is 560 bits: global CSRs, per-lane config CSRs, and per-lane executor state (PC, X, Y, OSR, ISR, CRC + mask, shift counts, pin levels/directions, delay state, divider counter, FIFO pointers/counts/overflow flags).
- Excluded: instruction memories and TX/RX FIFO memory contents (pointers and counts are scanned instead), host-SPI state, and implementation-only flags with no SPEC state (tapeout `armed`, golden `stalled` register).
- `div_cnt` is an implementation counter (tapeout counts down from DIV, golden counts up). Its chain position is identical in both models; cross-model bit-exact compares mask `lane*.div_cnt`.

Apply (force):

- APPLY loads live flops from the shadow chain only when every lane is disabled and global enable is 0, checked in RTL at the APPLY edge. If any lane or global enable is set, APPLY is refused and live state is unchanged. A successful apply intended for post-silicon debug (forcing PC, registers, or pin levels) is never pulsed during protocol execution; to resume normal operation afterwards, clear the strap and run the section 2 reset/host sequence.
- With DFT never active (strap 0 after reset and never raised), every DFT pin is inert, `uo_out[1]` reads 0, and all waveforms are bit-identical to the pre-DFT design. That strap-off path is a regression gate.
