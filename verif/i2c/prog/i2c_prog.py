"""I2C Master ISA programs for docs/SPEC.md (open-drain, 100 kHz SM & 400 kHz FM).

Uses Lane 0 (P = SDA, Q = SCL) in open-drain mode (PINMODE = 0x03) with
shift_dir = 1 (MSB first).

Timing at 60 MHz clk:
  - SM (100 kHz): DIV = 25 (416.67 ns/tick)
      * tLOW  = 14 ticks (5833 ns >= 4700 ns)
      * tHIGH = 11 ticks (4583 ns >= 4000 ns)
      * tVD;DAT <= 8 ticks (3333 ns <= 3450 ns)
      * tHD;STA = 10 ticks (4167 ns >= 4000 ns), tSU;STA/STO = 12 ticks (5000 ns)
  - FM (400 kHz): DIV = 6 (100.0 ns/tick)
      * tLOW  = 14 ticks (1400 ns >= 1300 ns)
      * tHIGH = 11 ticks (1100 ns >= 600 ns)
      * tVD;DAT <= 8 ticks (800 ns <= 900 ns)
      * tHD;STA = 10 ticks (1000 ns >= 600 ns), tSU;STA/STO = 12 ticks (1200 ns)
"""

JMP, WAIT, IN, OUT, SET, MOV, PULL, PUSH = range(8)

CLK_HZ = 60_000_000
DIV_SM = 25
DIV_FM = 6

# Default pin mapping on uio[1:0]: P (SDA) = uio[0], Q (SCL) = uio[1]
SDA_PIN = 0
SCL_PIN = 1
I2C_PINSEL = (SCL_PIN << 4) | SDA_PIN
I2C_PINMODE_OD = 0x03

JMP_ALWAYS = 0b000
JMP_X_EQ_0 = 0b001
JMP_Y_DEC = 0b011
JMP_P_HIGH = 0b100

WAIT_Q_HIGH = 0b011
IN_P = 0b000
OUT_P = 0b000
OUT_X = 0b100
OUT_Y = 0b101

SET_P_LVL = 0b000
SET_Q_LVL = 0b010

# Command byte encodings for i2c_rw_program / i2c_write_nack_program (MSB first):
CMD_STOP = 0x00      # bit7=0, bit6=0
CMD_START = 0x40     # bit7=0, bit6=1
CMD_WRITE = 0xB8     # bit7=1, bit6=0 (9th=1 release), bits[5:3]=7 (Y=7)
CMD_READ_ACK = 0xF8  # bit7=1, bit6=1 (9th=0 ACK),     bits[5:3]=7 (Y=7)
CMD_READ_NACK = 0xB8 # bit7=1, bit6=0 (9th=1 NACK),    bits[5:3]=7 (Y=7)


def enc(op, a=0, b=0, delay=0, side=0, side_tgt=0):
    return (
        ((op & 7) << 13)
        | ((side & 1) << 12)
        | ((side_tgt & 1) << 11)
        | ((delay & 7) << 8)
        | ((a & 7) << 5)
        | (b & 31)
    )


def i2c_rw_program():
    """Universal I2C master program (Write, Read ACK/NACK, S/Sr, STOP, stretch).

    Bit loop terminates on the OSR count (JMP OSR!=0) set by PULL, not on a
    Y counter loaded via OUT_Y: OUT_Y writes only Y[2:0] and the old Y_DEC
    loop wrapped Y to 0xFF on exit, so every byte after the first clocked
    256 bits. The OSR-count loop also keeps the first-bit setup after a
    repeated START inside tVD;DAT.
    """
    JMP_OSR_NZ = 0b110
    p = [
        enc(PULL, b=1),                        # 0 (L_cmd): pull cmd
        enc(OUT, a=OUT_X, b=1),                # 1: bit7 (0=ctrl, 1=byte)
        enc(JMP, a=JMP_X_EQ_0, b=20),          # 2: -> L_ctrl
        enc(OUT, a=OUT_X, b=1),                # 3: bit6 (0=9th 1, 1=9th 0 ACK)
        enc(PULL, b=1),                        # 4: pull TX byte (0xFF for reads)
        enc(OUT, a=OUT_P, b=1, delay=7),       # 5 (L_bit): SDA=bit (8 ticks)
        enc(SET, a=SET_Q_LVL, b=1),            # 6: release SCL
        enc(WAIT, a=WAIT_Q_HIGH, delay=7),     # 7: wait stretch + hold (8 ticks)
        enc(IN, a=IN_P, b=1, delay=1),         # 8: sample SDA (2 ticks -> 11 HIGH)
        enc(SET, a=SET_Q_LVL, b=0, delay=5),   # 9: SCL=0 (6 ticks -> 15 LOW + 11 HIGH = 26 ticks)
        enc(JMP, a=JMP_OSR_NZ, b=5),           # 10: next bit while OSR count != 0
        enc(PUSH, b=0),                        # 11: push sampled byte
        enc(JMP, a=JMP_X_EQ_0, b=15),          # 12: 0 -> release SDA (Write/NACK)
        enc(SET, a=SET_P_LVL, b=0, delay=7),   # 13: ACK (SDA=0)
        enc(JMP, a=JMP_ALWAYS, b=16),          # 14
        enc(SET, a=SET_P_LVL, b=1, delay=7),   # 15: NACK/release SDA
        enc(SET, a=SET_Q_LVL, b=1, delay=1),   # 16 (L_9hi): release SCL (2 ticks)
        enc(WAIT, a=WAIT_Q_HIGH, delay=7),     # 17: wait stretch + hold (11 HIGH)
        enc(SET, a=SET_Q_LVL, b=0),            # 18 (L_scl0): SCL=0
        enc(JMP, a=JMP_ALWAYS, b=0),           # 19: next cmd
        enc(OUT, a=OUT_X, b=1),                # 20 (L_ctrl): bit6 (1=Start/Sr, 0=Stop)
        enc(JMP, a=JMP_X_EQ_0, b=27),          # 21: -> L_stop
        enc(SET, a=SET_P_LVL, b=1, delay=7),   # 22 (L_start): release SDA while SCL low
        enc(SET, a=SET_Q_LVL, b=1, delay=3),   # 23: release SCL (4 ticks)
        enc(WAIT, a=WAIT_Q_HIGH, delay=7),     # 24: stretch + tSU;STA (12 ticks)
        enc(SET, a=SET_P_LVL, b=0, delay=7),   # 25: SDA=0 (START/Sr, 8 ticks)
        enc(JMP, a=JMP_ALWAYS, b=18, delay=1), # 26: +2 ticks = 10 tHD;STA -> SCL=0
        enc(SET, a=SET_P_LVL, b=0, delay=7),   # 27 (L_stop): SDA=0 while SCL low
        enc(SET, a=SET_Q_LVL, b=1, delay=3),   # 28: release SCL (4 ticks)
        enc(WAIT, a=WAIT_Q_HIGH, delay=7),     # 29: tSU;STO (12 ticks)
        enc(SET, a=SET_P_LVL, b=1, delay=7),   # 30: STOP (SDA=1)
        enc(JMP, a=JMP_ALWAYS, b=0),           # 31: -> L_cmd
    ]
    assert len(p) <= 64, len(p)
    return p

def i2c_write_nack_program():
    """29-word data-only write program (<=4 TX FIFO bytes, aborts to STOP on NACK).

    TX FIFO holds ONLY the write bytes (1..4 non-zero bytes: AW, DW...).
    When TX FIFO empties, PULL(b=0) loads OSR=X=0 -> STOP.
    """
    p = [
        enc(SET, a=SET_P_LVL, b=1, delay=7),   # 0: idle SDA=1 (also P=1,Q=1)
        enc(SET, a=SET_Q_LVL, b=1, delay=3),   # 1: idle SCL=1 -> wait tSU;STA
        enc(WAIT, a=WAIT_Q_HIGH, delay=7),     # 2
        enc(SET, a=SET_P_LVL, b=0, delay=7),   # 3: START (8 ticks)
        enc(SET, a=SET_P_LVL, b=0, delay=1),   # 4: +2 = 10 ticks tHD;STA
        enc(SET, a=SET_Q_LVL, b=0, delay=3),   # 5: SCL=0 (4 ticks)
        enc(PULL, b=0),                        # 6 (L_next): pull byte or X=0
        enc(MOV, a=0b010, b=0b000),            # 7: X = OSR
        enc(JMP, a=JMP_X_EQ_0, b=24),          # 8: empty -> L_stop (SCL already low)
        enc(MOV, a=0b010, b=0b011),            # 9: restore X = Y (0)
        enc(OUT, a=OUT_P, b=1, delay=7),       # 10 (L_bit): SDA=bit (8 ticks)
        enc(SET, a=SET_Q_LVL, b=1),            # 11: release SCL
        enc(WAIT, a=WAIT_Q_HIGH, delay=7),     # 12: stretch + 8 ticks HIGH
        enc(MOV, a=0b011, b=0b011, delay=2),   # 13: +3 = 11 ticks HIGH post-stretch
        enc(SET, a=SET_Q_LVL, b=0, delay=6),   # 14: SCL=0 (7 ticks)
        enc(JMP, a=0b110, b=10),               # 15: JMP OSR!=0 -> L_bit (16 LOW, 11 HIGH)
        enc(SET, a=SET_P_LVL, b=1, delay=7),   # 16: release SDA for 9th ACK
        enc(SET, a=SET_Q_LVL, b=1),            # 17: release SCL
        enc(WAIT, a=WAIT_Q_HIGH, delay=7),     # 18: stretch + 8 ticks HIGH
        enc(MOV, a=0b011, b=0b011, delay=2),   # 19: +3 = 11 ticks HIGH post-stretch
        enc(JMP, a=JMP_P_HIGH, b=23),          # 20: NACK (SDA==1) -> L_nack_stop
        enc(SET, a=SET_Q_LVL, b=0, delay=3),   # 21: SCL=0 (4 ticks)
        enc(JMP, a=JMP_ALWAYS, b=6),           # 22: next byte -> 10: OUT P within 9 ticks
        enc(SET, a=SET_Q_LVL, b=0, delay=7),   # 23 (L_nack_stop): drop SCL before STOP
        enc(SET, a=SET_P_LVL, b=0, delay=7),   # 24 (L_stop): SDA=0 while SCL=0
        enc(SET, a=SET_Q_LVL, b=1, delay=3),   # 25: release SCL
        enc(WAIT, a=WAIT_Q_HIGH, delay=7),     # 26: tSU;STO (12 ticks)
        enc(SET, a=SET_P_LVL, b=1, delay=7),   # 27: STOP
        enc(JMP, a=JMP_ALWAYS, b=28),          # 28: spin idle
    ]
    assert len(p) <= 32, len(p)
    return p


def i2c_rd1_program():
    """32-word single-byte read program (1 TX FIFO byte: AR). Reads 1 byte, NACKs, STOPs."""
    p = [
        enc(SET, a=0b100, b=0b11, delay=7),    # 0: idle SDA=1, SCL=1 (8 ticks)
        enc(IN, a=IN_P, b=3),                  # 1: ISR = 7
        enc(MOV, a=0b011, b=0b001),            # 2: Y = 7
        enc(PUSH, b=0),                        # 3: clear ISR=0
        enc(SET, a=SET_P_LVL, b=0, delay=7),   # 4: START (8 ticks)
        enc(SET, a=SET_P_LVL, b=0, delay=1),   # 5: +2 = 10 ticks tHD;STA
        enc(SET, a=SET_Q_LVL, b=0, delay=5),   # 6: SCL=0 (6 ticks)
        enc(PULL, b=1),                        # 7: pull AR (1 tick)
        enc(OUT, a=OUT_P, b=1, delay=7),       # 8 (L_ar): SDA=bit (8 ticks -> 15 LOW on bit7)
        enc(SET, a=SET_Q_LVL, b=1, delay=2),   # 9: release SCL
        enc(WAIT, a=WAIT_Q_HIGH, delay=7),     # 10: 11 ticks HIGH
        enc(SET, a=SET_Q_LVL, b=0, delay=6),   # 11: SCL=0 (7 ticks)
        enc(JMP, a=0b110, b=8),                # 12: JMP OSR!=0 -> L_ar (16 LOW)
        enc(SET, a=SET_P_LVL, b=1, delay=7),   # 13: release SDA for target ACK
        enc(SET, a=SET_Q_LVL, b=1, delay=2),   # 14
        enc(WAIT, a=WAIT_Q_HIGH, delay=7),     # 15
        enc(SET, a=SET_Q_LVL, b=0, delay=7),   # 16: SCL=0 (8 ticks)
        enc(SET, a=SET_P_LVL, b=1, delay=7),   # 17 (L_rbit): release SDA (8 ticks -> 16 LOW)
        enc(SET, a=SET_Q_LVL, b=1, delay=0),   # 18: release SCL
        enc(WAIT, a=WAIT_Q_HIGH, delay=7),     # 19
        enc(IN, a=IN_P, b=1, delay=1),         # 20: sample SDA (11 ticks HIGH)
        enc(SET, a=SET_Q_LVL, b=0, delay=6),   # 21: SCL=0 (7 ticks)
        enc(JMP, a=JMP_Y_DEC, b=17),           # 22: next read bit (1 + 7 + 8 = 16 LOW)
        enc(PUSH, b=0, delay=7),               # 23: push read byte (+8 ticks -> 16 LOW before NACK)
        enc(SET, a=SET_Q_LVL, b=1, delay=2),   # 24: 9th NACK SCL=1
        enc(WAIT, a=WAIT_Q_HIGH, delay=7),     # 25
        enc(SET, a=SET_Q_LVL, b=0, delay=7),   # 26: SCL=0
        enc(SET, a=SET_P_LVL, b=0, delay=7),   # 27: SDA=0 while SCL=0
        enc(SET, a=SET_Q_LVL, b=1, delay=3),   # 28: release SCL
        enc(WAIT, a=WAIT_Q_HIGH, delay=7),     # 29: tSU;STO
        enc(SET, a=SET_P_LVL, b=1, delay=7),   # 30: STOP
        enc(JMP, a=JMP_ALWAYS, b=31),          # 31: spin idle
    ]
    assert len(p) <= 32, len(p)
    return p


def is_write_only_case(case):
    return all(s[0] in ("S", "P", "AW", "DW", "HOLD", "FS") for s in case["steps"])


def is_rd1_case(case):
    return [s[0] for s in case["steps"]] == ["S", "AR", "DR", "P"]


def encode_case_fifo(case):
    """Translate a case from i2c_cases.py into (program, tx_bytes, expected_reads)."""
    if is_write_only_case(case):
        tx = []
        for s in case["steps"]:
            if s[0] == "AW":
                tx.append((s[1] << 1) | 0)
            elif s[0] == "DW":
                tx.append(s[1] & 0xFF)
        return i2c_write_nack_program(), tx, []

    if is_rd1_case(case):
        ar = next(s[1] for s in case["steps"] if s[0] == "AR")
        dr = next(s[1] for s in case["steps"] if s[0] == "DR")
        return i2c_rd1_program(), [(ar << 1) | 1], [dr & 0xFF]

    tx_bytes = []
    expected_reads = []
    for step in case["steps"]:
        op = step[0]
        if op in ("HOLD", "FS"):
            continue
        if op in ("S", "SR"):
            tx_bytes.append(CMD_START)
        elif op == "P":
            tx_bytes.append(CMD_STOP)
        elif op == "AW":
            tx_bytes.extend((CMD_WRITE, (step[1] << 1) | 0))
        elif op == "AR":
            tx_bytes.extend((CMD_WRITE, (step[1] << 1) | 1))
        elif op == "DW":
            tx_bytes.extend((CMD_WRITE, step[1] & 0xFF))
        elif op == "DR":
            ack = step[2]
            cmd = CMD_READ_ACK if ack == "ACK" else CMD_READ_NACK
            tx_bytes.extend((cmd, 0xFF))
            expected_reads.append(step[1] & 0xFF)
        else:
            raise ValueError(f"Unsupported I2C step: {step}")
    return i2c_rw_program(), tx_bytes, expected_reads


async def load_program(host, program, div, role=None):
    """Load I2C master program onto Lane 0 (open-drain, MSB-first)."""
    await host.write(0, 0x10, 0)
    await host.write_imem(0, program)
    await host.write(0, 0x11, div)
    await host.write(0, 0x12, I2C_PINSEL)
    await host.write(0, 0x13, I2C_PINMODE_OD)
    await host.write(0, 0x14, 0)
    if role is not None:
        await host.write(0, 0x18, role)
    await host.write(0, 0x10, (1 << 2))  # shift_dir=1 (MSB first), disabled
