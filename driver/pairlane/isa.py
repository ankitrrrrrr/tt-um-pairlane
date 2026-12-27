"""Pure-Python assembler for the pair-lane ISA (docs/SPEC.md sections 4-5).

No cocotb or hardware dependency: this module is the single encoding
reference shared by the host driver, the assembler CLI, and the examples.
Encodings for pre-existing programs are bit-identical to ``test/isa_util.py``;
the section 5.8 extension sources (INC/XOR/CRC/MOV-to-PC long jump) and the
64-word program store are additive.

Deliberately absent: any ROLE register helper. ROLE (SPEC section 4, 0x18)
is a host label with no silicon effect and is not part of this public API,
so removing it from the SPEC later stays a small change.
"""

# --- instruction opcodes ([15:13]) -------------------------------------------
JMP, WAIT, IN, OUT, SET, MOV, PULL, PUSH = range(8)

# --- host SPI opcodes ([31:28], SPEC section 3) -------------------------------
SPI_NOP, SPI_WRITE, SPI_READ, SPI_WIMEM = 0x0, 0x1, 0x2, 0x3

# --- registers (SPEC section 4) ------------------------------------------------
REG_ID = 0x00
REG_CTRL = 0x01
REG_STATUS = 0x02
REG_ROLEMAP = 0x03
REG_LCTRL = 0x10
REG_DIV = 0x11
REG_PINSEL = 0x12
REG_PINMODE = 0x13
REG_PC = 0x14
REG_TX = 0x15
REG_RX = 0x16
REG_FSTAT = 0x17
# 0x18 ROLE intentionally not exposed in the driver API (see module docstring).

DEVICE_ID = 0x5031
IMEM_WORDS = 64  # per-lane program store (SPEC sections 1, 5)
CLK_HZ = 60_000_000

# --- JMP conditions (field A) --------------------------------------------------
JMP_ALWAYS = 0b000
JMP_X_EQ_0 = 0b001
JMP_X_DEC = 0b010
JMP_Y_DEC = 0b011
JMP_P_HIGH = 0b100
JMP_Q_HIGH = 0b101
JMP_OSR_NZ = 0b110
JMP_ISR_NZ = 0b111

# --- WAIT conditions (field A) -------------------------------------------------
WAIT_P_LOW = 0b000
WAIT_P_HIGH = 0b001
WAIT_Q_LOW = 0b010
WAIT_Q_HIGH = 0b011
WAIT_R_LOW = 0b100
WAIT_R_HIGH = 0b101
WAIT_S_LOW = 0b110
WAIT_S_HIGH = 0b111

# --- IN sources / OUT destinations / SET destinations --------------------------
IN_P, IN_Q, IN_R, IN_S = 0b000, 0b001, 0b010, 0b011
OUT_P, OUT_Q, OUT_R, OUT_S, OUT_X, OUT_Y = 0b000, 0b001, 0b010, 0b011, 0b100, 0b101
SET_P_LVL, SET_P_DIR, SET_Q_LVL, SET_Q_DIR = 0b000, 0b001, 0b010, 0b011
SET_PQ_LVL, SET_R_LVL, SET_S_LVL, SET_RS_LVL = 0b100, 0b101, 0b110, 0b111

# --- MOV sources (field B[2:0]) -------------------------------------------------
# Base sources (extension selector field B[4:3] = 00):
MOV_SRC_OSR = 0b000
MOV_SRC_ISR = 0b001
MOV_SRC_X = 0b010
MOV_SRC_Y = 0b011
MOV_SRC_PINS = 0b100
MOV_SRC_INC = 0b101  # old destination value + 1 (8-bit wrap)
MOV_SRC_XOR_P = 0b110  # old destination value XOR {7'b0, P}
MOV_SRC_ZERO = 0b111
# Extension sources (field B[4:3] = 01):
MOV_SRC_CRC_TOP8 = 0b000  # crc[14:7]
MOV_SRC_CRC_BOT7 = 0b001  # {1'b0, crc[6:0]}
MOV_SRC_CRC_LO8 = 0b010  # crc[7:0]
MOV_SRC_ZERO_EXT = 0b011
MOV_SRC_XOR_Q = 0b100  # old destination value XOR {7'b0, Q}
# 101-111 with extension 01 repeat the base sources.

# --- MOV destinations (field A) -------------------------------------------------
MOV_DST_OSR = 0b000
MOV_DST_ISR = 0b001
MOV_DST_X = 0b010
MOV_DST_Y = 0b011
MOV_DST_PINS = 0b100
MOV_DST_CRC_LO = 0b101  # base: crc[7:0] = source; extension 01: PC = source[5:0] (long jump to words 32-63)
MOV_DST_PC = 0b101  # alias, meaningful only with ext=0b01
MOV_DST_CRC_HI = 0b110  # crc[14:8] = source[6:0]
MOV_DST_CRC_CTL = 0b111  # CRC step-mask control (SPEC 5.8/5.11)

EXT_BASE = 0b00
EXT_EXT = 0b01


def enc(op, a=0, b=0, delay=0, side=0, side_tgt=0):
    """Encode one 16-bit instruction word (SPEC section 5)."""
    return (
        ((op & 0x7) << 13)
        | ((side & 0x1) << 12)
        | ((side_tgt & 0x1) << 11)
        | ((delay & 0x7) << 8)
        | ((a & 0x7) << 5)
        | (b & 0x1F)
    )


def asm_jmp(cond, target, delay=0, side=0, side_tgt=0):
    if not 0 <= target <= 31:
        raise ValueError(f"JMP target {target} outside 5-bit field (0-31); use mov_to_pc() for words 32-63")
    return enc(JMP, a=cond, b=target, delay=delay, side=side, side_tgt=side_tgt)


def asm_wait(cond, b=0, delay=0, side=0, side_tgt=0):
    return enc(WAIT, a=cond, b=b, delay=delay, side=side, side_tgt=side_tgt)


def asm_in(src, count=1, delay=0, side=0, side_tgt=0):
    return enc(IN, a=src, b=count & 0x7, delay=delay, side=side, side_tgt=side_tgt)


def asm_out(dst, count=1, delay=0, side=0, side_tgt=0):
    return enc(OUT, a=dst, b=count & 0x7, delay=delay, side=side, side_tgt=side_tgt)


def asm_set(dst, val, delay=0, side=0, side_tgt=0):
    return enc(SET, a=dst, b=val & 0x1F, delay=delay, side=side, side_tgt=side_tgt)


def asm_mov(dst, src, ext=EXT_BASE, delay=0, side=0, side_tgt=0):
    """MOV with extension selector in field B[4:3] (SPEC 5.8). ext=0 is the legacy encoding."""
    return enc(MOV, a=dst, b=((ext & 0x3) << 3) | (src & 0x7), delay=delay, side=side, side_tgt=side_tgt)


def mov_inc(dst, delay=0):
    return asm_mov(dst, MOV_SRC_INC, delay=delay)


def mov_xor_p(dst, delay=0):
    return asm_mov(dst, MOV_SRC_XOR_P, delay=delay)


def mov_xor_q(dst, delay=0):
    return asm_mov(dst, MOV_SRC_XOR_Q, ext=EXT_EXT, delay=delay)


def mov_zero(dst, delay=0):
    return asm_mov(dst, MOV_SRC_ZERO, delay=delay)


def mov_to_pc(src_reg, delay=0):
    """Long jump: next PC = source[5:0], reaching imem words 32-63 (SPEC 5.8)."""
    return asm_mov(MOV_DST_PC, src_reg, ext=EXT_EXT, delay=delay)


def crc_ctl(mask=None, clear=False):
    """MOV to CRC_CTL (SPEC 5.8): select the step mask and/or clear the CRC register.

    mask=1/clear=False -> ext 10 (mask on, crc preserved)
    mask=0/clear=False -> ext 11 (mask off, crc preserved)
    mask=1/clear=True  -> ext 01 (crc = 0, mask on)
    mask=m/clear=True  -> ext 00 (mask = m, and crc = 0 if source[1] = 1)
    """
    if mask is None:
        raise ValueError("crc_ctl requires mask=0 or mask=1")
    if clear and mask:
        return asm_mov(MOV_DST_CRC_CTL, 0b000, ext=0b01)
    if clear:
        return asm_mov(MOV_DST_CRC_CTL, 0b011, ext=0b00)  # src[1]=1 clears, src[0]=0 mask off
    if mask:
        return asm_mov(MOV_DST_CRC_CTL, 0b000, ext=0b10)
    return asm_mov(MOV_DST_CRC_CTL, 0b000, ext=0b11)


def crc_on():
    return crc_ctl(mask=1)


def crc_off():
    return crc_ctl(mask=0)


def crc_clear_and_on():
    return crc_ctl(mask=1, clear=True)


def asm_pull(block=True, b=None, delay=0, side=0, side_tgt=0):
    val = (1 if block else 0) if b is None else b
    return enc(PULL, b=val, delay=delay, side=side, side_tgt=side_tgt)


def asm_push(block=True, b=None, delay=0, side=0, side_tgt=0):
    val = (1 if block else 0) if b is None else b
    return enc(PUSH, b=val, delay=delay, side=side, side_tgt=side_tgt)


def pinsel(p_idx, q_idx):
    return ((q_idx & 0x7) << 4) | (p_idx & 0x7)


def host_word(op, lane, addr, data):
    """Pack one 32-bit host SPI word (SPEC section 3)."""
    return ((op & 0xF) << 28) | ((lane & 0xF) << 24) | ((addr & 0xFF) << 16) | (data & 0xFFFF)


def validate_program(words):
    """Return `words` as a list, raising unless it fits the 64x16 store."""
    words = list(words)
    if len(words) > IMEM_WORDS:
        raise ValueError(f"program has {len(words)} words; lane imem holds {IMEM_WORDS}")
    for i, w in enumerate(words):
        if not isinstance(w, int) or not 0 <= w <= 0xFFFF:
            raise ValueError(f"word {i}: {w!r} is not a 16-bit instruction")
    return words


def crc8_smbus_pec(data):
    """SMBus PEC: CRC-8, polynomial x^8 + x^2 + x + 1 (0x07), init 0, MSB first.

    SPEC section 8: a host program computes PEC and shifts it as a lane
    program byte; this is the host-side helper for that byte.
    """
    crc = 0
    for byte in data:
        crc ^= byte & 0xFF
        for _ in range(8):
            crc = ((crc << 1) ^ 0x07) & 0xFF if crc & 0x80 else (crc << 1) & 0xFF
    return crc
