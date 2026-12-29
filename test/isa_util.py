"""Spec-only ISA assembler, strict SPI host driver, and pad wire model.

Derived exclusively from docs/SPEC.md without inspecting RTL files.
"""

from cocotb.triggers import ClockCycles, ReadWrite, RisingEdge

# Opcodes ([15:13])
JMP, WAIT, IN, OUT, SET, MOV, PULL, PUSH = range(8)

# Host SPI opcodes ([31:28])
SPI_NOP, SPI_WRITE, SPI_READ, SPI_WIMEM = 0x0, 0x1, 0x2, 0x3

# Register addresses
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
REG_ROLE = 0x18

# JMP conditions (field A)
JMP_ALWAYS = 0b000
JMP_X_EQ_0 = 0b001
JMP_X_DEC = 0b010
JMP_Y_DEC = 0b011
JMP_P_HIGH = 0b100
JMP_Q_HIGH = 0b101
JMP_OSR_NZ = 0b110
JMP_ISR_NZ = 0b111

# WAIT conditions (field A)
WAIT_P_LOW = 0b000
WAIT_P_HIGH = 0b001
WAIT_Q_LOW = 0b010
WAIT_Q_HIGH = 0b011
WAIT_R_LOW = 0b100
WAIT_R_HIGH = 0b101
WAIT_S_LOW = 0b110
WAIT_S_HIGH = 0b111

# IN sources (field A)
IN_P, IN_Q, IN_R, IN_S = 0b000, 0b001, 0b010, 0b011

# OUT destinations (field A)
OUT_P, OUT_Q, OUT_R, OUT_S, OUT_X, OUT_Y = 0b000, 0b001, 0b010, 0b011, 0b100, 0b101

# SET destinations (field A)
SET_P_LVL = 0b000
SET_P_DIR = 0b001
SET_Q_LVL = 0b010
SET_Q_DIR = 0b011
SET_PQ_LVL = 0b100
SET_R_LVL = 0b101
SET_S_LVL = 0b110
SET_RS_LVL = 0b111

# MOV sources/destinations
MOV_OSR, MOV_ISR, MOV_X, MOV_Y, MOV_PINS = 0b000, 0b001, 0b010, 0b011, 0b100

# MOV base sources (SPEC 5.8, extension selector field B[4:3] = 00)
MOV_SRC_OSR, MOV_SRC_ISR, MOV_SRC_X, MOV_SRC_Y, MOV_SRC_PINS = 0b000, 0b001, 0b010, 0b011, 0b100
MOV_SRC_INC, MOV_SRC_XOR_P, MOV_SRC_ZERO = 0b101, 0b110, 0b111
# MOV extension sources (extension selector = 01)
MOV_SRC_CRC_TOP8, MOV_SRC_CRC_BOT7, MOV_SRC_CRC_LO8 = 0b000, 0b001, 0b010
MOV_SRC_ZERO_EXT, MOV_SRC_XOR_Q = 0b011, 0b100

# MOV destinations (field A); 101 is CRC_LO base / PC with extension 01 (long jump)
MOV_DST_OSR, MOV_DST_ISR, MOV_DST_X, MOV_DST_Y, MOV_DST_PINS = 0b000, 0b001, 0b010, 0b011, 0b100
MOV_DST_CRC_LO, MOV_DST_PC, MOV_DST_CRC_HI, MOV_DST_CRC_CTL = 0b101, 0b101, 0b110, 0b111

IMEM_WORDS = 64  # SPEC sections 1 and 5: 64-word program store per lane
EXT_CRC = 0b01  # field B[4:3] selector for CRC_TOP8/BOT7/LO8/XOR_Q and MOV-to-PC


def enc(op, a=0, b=0, delay=0, side=0, side_tgt=0):
    """Encode a 16-bit instruction word per SPEC.md section 5."""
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
        raise ValueError("JMP needs a 5-bit target (0..31)")
    return enc(JMP, a=cond, b=target, delay=delay, side=side, side_tgt=side_tgt)


def asm_wait(cond, b=0, delay=0, side=0, side_tgt=0):
    return enc(WAIT, a=cond, b=b, delay=delay, side=side, side_tgt=side_tgt)


def asm_in(src, count=1, delay=0, side=0, side_tgt=0):
    return enc(IN, a=src, b=count & 0x7, delay=delay, side=side, side_tgt=side_tgt)


def asm_out(dst, count=1, delay=0, side=0, side_tgt=0):
    return enc(OUT, a=dst, b=count & 0x7, delay=delay, side=side, side_tgt=side_tgt)


def asm_set(dst, val, delay=0, side=0, side_tgt=0):
    return enc(SET, a=dst, b=val & 0x1F, delay=delay, side=side, side_tgt=side_tgt)


def asm_mov(dst, src, ext=0, delay=0, side=0, side_tgt=0):
    """MOV with extension selector in field B[4:3] (SPEC 5.8); ext=0 is the legacy encoding."""
    return enc(MOV, a=dst, b=((ext & 0x3) << 3) | (src & 0x7), delay=delay, side=side, side_tgt=side_tgt)


def asm_mov_inc(dst, delay=0):
    return asm_mov(dst, MOV_SRC_INC, delay=delay)


def asm_mov_xor_p(dst, delay=0):
    return asm_mov(dst, MOV_SRC_XOR_P, delay=delay)


def asm_mov_xor_q(dst, delay=0):
    return asm_mov(dst, MOV_SRC_XOR_Q, ext=0b01, delay=delay)


def asm_mov_zero(dst, delay=0):
    return asm_mov(dst, MOV_SRC_ZERO, delay=delay)


def asm_mov_to_pc(src_reg, delay=0):
    """Long jump: next PC = source[5:0], reaching imem words 32-63 (SPEC 5.8)."""
    return asm_mov(MOV_DST_PC, src_reg, ext=0b01, delay=delay)


def asm_mov_crc(src, dst=MOV_DST_X, delay=0):
    """Read a CRC field (top8/bot7/lo8 extension sources) into dst."""
    return asm_mov(dst, src, ext=0b01, delay=delay)


def asm_crc_ctl(mask, clear=False, delay=0):
    """MOV to CRC_CTL (SPEC 5.8): step-mask select, optional clear. See driver isa.crc_ctl."""
    if clear and mask:
        return asm_mov(MOV_DST_CRC_CTL, 0b000, ext=0b01, delay=delay)
    if clear:
        return asm_mov(MOV_DST_CRC_CTL, 0b011, ext=0b00, delay=delay)
    if mask:
        return asm_mov(MOV_DST_CRC_CTL, 0b000, ext=0b10, delay=delay)
    return asm_mov(MOV_DST_CRC_CTL, 0b000, ext=0b11, delay=delay)


def asm_movx(dst, src3, ext=0, delay=0, side=0, side_tgt=0):
    """MOV with explicit field B[4:3] extension selector (SPEC 5.8)."""
    return enc(MOV, a=dst, b=((ext & 0x3) << 3) | (src3 & 0x7), delay=delay, side=side, side_tgt=side_tgt)


def asm_pull(block=True, b=None, delay=0, side=0, side_tgt=0):
    val = (1 if block else 0) if b is None else b
    return enc(PULL, b=val, delay=delay, side=side, side_tgt=side_tgt)


def asm_push(block=True, b=None, delay=0, side=0, side_tgt=0):
    val = (1 if block else 0) if b is None else b
    return enc(PUSH, b=val, delay=delay, side=side, side_tgt=side_tgt)


def pinsel(p_idx, q_idx):
    return ((q_idx & 0x7) << 4) | (p_idx & 0x7)


class StrictHost:
    """Host SPI mode 0 driver checking full SPEC.md section 3 invariants."""

    def __init__(self, dut, ui_extra=0):
        self.dut = dut
        self.ui_extra = (ui_extra & 0x1F) << 3

    def _pack_ui(self, sck, mosi, cs):
        self.dut.ui_in.value = self.ui_extra | ((cs & 1) << 2) | ((mosi & 1) << 1) | (sck & 1)

    async def idle(self, cycles=2):
        self._pack_ui(0, 0, 1)
        await ClockCycles(self.dut.clk, cycles)

    async def begin(self):
        await self.idle()
        self._pack_ui(0, 0, 0)
        await ClockCycles(self.dut.clk, 3)

    async def end(self):
        await self.idle()

    async def xfer_raw(self, word):
        """Send one 32-bit word with CS_n low; assert uo_out[7:1] == 0."""
        miso = 0
        for i in range(32):
            bit = (word >> (31 - i)) & 1
            self._pack_ui(0, bit, 0)
            await ClockCycles(self.dut.clk, 2)
            self._pack_ui(1, bit, 0)
            await RisingEdge(self.dut.clk)
            await ReadWrite()
            uo = int(self.dut.uo_out.value)
            assert (uo >> 1) == 0, f"uo_out[7:1] non-zero: {uo:#04x}"
            miso = ((miso << 1) | (uo & 1)) & 0xFFFFFFFF
            await ClockCycles(self.dut.clk, 1)
            self._pack_ui(0, bit, 0)
            await ClockCycles(self.dut.clk, 2)
        return miso

    @staticmethod
    def cmd(op, lane, addr, data):
        return (
            ((op & 0xF) << 28)
            | ((lane & 0xF) << 24)
            | ((addr & 0xFF) << 16)
            | (data & 0xFFFF)
        )

    async def nop_raw(self, lane=0, addr=0, data=0):
        return await self.xfer_raw(self.cmd(SPI_NOP, lane, addr, data))

    async def write_raw(self, lane, addr, data, op=SPI_WRITE):
        return await self.xfer_raw(self.cmd(op, lane, addr, data))

    async def read_raw(self, lane, addr):
        prev = await self.xfer_raw(self.cmd(SPI_READ, lane, addr, 0))
        res = await self.nop_raw()
        assert (res >> 24) == 0, f"READ MISO[31:24] non-zero: {res:#010x}"
        assert ((res >> 16) & 0xFF) == (addr & 0xFF), (
            f"READ MISO[23:16] addr mismatch: got {(res >> 16) & 0xFF:#x}, exp {addr & 0xFF:#x}"
        )
        return prev, res & 0xFFFF

    async def write(self, lane, addr, data, op=SPI_WRITE):
        await self.write_raw(lane, addr, data, op=op)

    async def read(self, lane, addr):
        _, val = await self.read_raw(lane, addr)
        return val

    async def write_imem(self, lane, program, pad_zero=True):
        assert len(program) <= IMEM_WORDS
        for i, word in enumerate(program):
            await self.write(lane, i, word, op=SPI_WIMEM)
        if pad_zero:
            for i in range(len(program), IMEM_WORDS):
                await self.write(lane, i, 0, op=SPI_WIMEM)
        # PC and MOV-to-PC now address 6 bits (words 0-63); JMP targets
        # remain field B (0-31) per SPEC 5.1/5.8.

    async def load_lane(self, lane, program, div=1, psel=0, pmode=0, pc=0, shift_dir=0, gang=0):
        await self.write(lane, REG_LCTRL, 0)
        await self.write_imem(lane, program)
        await self.write(lane, REG_DIV, div)
        await self.write(lane, REG_PINSEL, psel)
        await self.write(lane, REG_PINMODE, pmode)
        await self.write(lane, REG_PC, pc)
        await self.write(lane, REG_LCTRL, ((shift_dir & 1) << 2) | ((gang & 1) << 1))

    async def push_tx(self, lane, byte):
        await self.write(lane, REG_TX, byte & 0xFF)

    async def pop_rx(self, lane):
        return (await self.read(lane, REG_RX)) & 0xFF

    async def fstat(self, lane):
        return await self.read(lane, REG_FSTAT)


async def reset_dut(dut, uio_in=0, ena=1, ui_extra=0):
    dut.ena.value = ena
    dut.ui_in.value = ((ui_extra & 0x1F) << 3) | 0b100
    dut.uio_in.value = uio_in
    dut.loopback.value = 0
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 5)
    assert int(dut.uio_oe.value) == 0, f"uio_oe non-zero in reset: {dut.uio_oe.value}"
    assert int(dut.uio_out.value) == 0, f"uio_out non-zero in reset: {dut.uio_out.value}"
    assert (int(dut.uo_out.value) >> 1) == 0, f"uo_out[7:1] non-zero in reset: {dut.uo_out.value}"
    dut.rst_n.value = 1
    await ClockCycles(dut.clk, 2)
    assert int(dut.uio_oe.value) == 0
    assert int(dut.uio_out.value) == 0
