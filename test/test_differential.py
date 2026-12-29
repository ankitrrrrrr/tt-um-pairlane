"""Tapeout-vs-golden differential smoke on the SHARED host port (SPEC 3/4/5).

tb.v instantiates tt_um_pairlane (dut.uo_out/uio_out/uio_oe) and the golden
tt_um_pair_lane (dut.g_uo_out/g_uio_out/g_uio_oe) driven by the same ui_in /
clk / rst_n / ena, and both receive the same pin_in wire (derived from the
tapeout pads only).  Issuing each host word once therefore loads identical
lane-0 programs/FIFOs into BOTH chips simultaneously.

Compare strategy (documented choice): a dual-capture Host records both MISO
streams bit-by-bit with the exact host_spi timing.  Per-word read results are
NOT compared in isolation during a transfer (the golden model commits its
read result earlier than the tapeout input synchronizer, so a bit-level
per-word compare can be skewed by a few clk).  Instead, after each READ a
settle NOP is issued, completion is polled via FSTAT from BOTH chips until
both RX counts reach the expected depth, and the definitive comparison is
(a) the full RX FIFO pop sequences of both chips against a hand-computed
expected sequence, and (b) the final pad levels (uio_out/uio_oe vs
g_uio_out/g_uio_oe) masked to the lane-0 pads, sampled after settling.

Loopback tests set dut.loopback=1 (tb ties uio bit1 to the resolved tapeout
pad0, which the identical golden program drives the same way) and use DIV=16
plus OUT/IN delays so pins are stable for many clk before being sampled,
which absorbs the tapeout pin synchronizer skew.  Non-loopback pin tests
hold uio_in constant from cocotb.

Programs: (a) OUT/IN/SET/JMP loopback, (b) MOV INC/XOR_P/XOR_Q/ZERO and the
SPEC 5.11 CRC (clear+mask ext01, OUT_P stepping, IN_Q loopback stepping,
mask-off ext11 / mask-on ext10 preservation, CRC_LO/CRC_HI load + INC on
CRC_LO + TOP8/BOT7/LO8 readback), (c) MOV to pins + OSR/ISR/X/Y round
trips, (d) MOV-to-PC jump to word 35, (e) PC wrap 63->0.
"""

import cocotb
from cocotb.triggers import ClockCycles, ReadOnly, RisingEdge

from bench_common import reset, start_clock
from isa_util import (
    EXT_CRC,
    IN_Q,
    JMP_ALWAYS,
    JMP_OSR_NZ,
    MOV_DST_CRC_HI,
    MOV_DST_CRC_LO,
    MOV_DST_CRC_CTL,
    MOV_DST_ISR,
    MOV_DST_OSR,
    MOV_DST_PINS,
    MOV_DST_X,
    MOV_DST_Y,
    MOV_SRC_CRC_BOT7,
    MOV_SRC_CRC_LO8,
    MOV_SRC_CRC_TOP8,
    MOV_SRC_ISR,
    MOV_SRC_OSR,
    MOV_SRC_PINS,
    MOV_SRC_X,
    MOV_SRC_Y,
    OUT_P,
    REG_CTRL,
    REG_DIV,
    REG_FSTAT,
    REG_ID,
    REG_LCTRL,
    REG_PC,
    REG_PINMODE,
    REG_PINSEL,
    REG_ROLEMAP,
    REG_RX,
    SET_P_DIR,
    SET_P_LVL,
    SET_Q_DIR,
    asm_crc_ctl,
    asm_in,
    asm_jmp,
    asm_mov,
    asm_mov_crc,
    asm_mov_inc,
    asm_mov_to_pc,
    asm_mov_xor_p,
    asm_mov_xor_q,
    asm_mov_zero,
    asm_out,
    asm_pull,
    asm_push,
    asm_set,
    asm_movx,
    enc,
    pinsel,
)

# Host SPI opcodes (host_spi.py / isa_util.py)
NOP, WRITE, READ, WIMEM = 0x0, 0x1, 0x2, 0x3


def crc_step(crc, bit):
    """SPEC 5.11 step: fb = crc[14]^bit; crc = {crc[13:0],0} ^ (fb?0x4599:0)."""
    fb = ((crc >> 14) & 1) ^ (bit & 1)
    crc = ((crc << 1) & 0x7FFF) ^ (0x4599 if fb else 0)
    return crc & 0x7FFF


def crc_over(bits, crc=0):
    for b in bits:
        crc = crc_step(crc, b)
    return crc


def lsb_bits(byte):
    return [(byte >> i) & 1 for i in range(8)]


class DiffHost:
    """Host SPI capturing tapeout (uo_out[0]) and golden (g_uo_out[0]) MISO."""

    def __init__(self, dut):
        self.dut = dut
        self.last_words_t = []
        self.last_words_g = []

    def _pack_ui(self, sck, mosi, cs):
        self.dut.ui_in.value = (cs << 2) | (mosi << 1) | sck

    async def idle(self):
        self._pack_ui(0, 0, 1)
        await ClockCycles(self.dut.clk, 2)

    async def _xfer(self, word):
        """One 32-bit word, CS already low. Returns (tapeout, golden) MISO."""
        miso_t = miso_g = 0
        for i in range(32):
            bit = (word >> (31 - i)) & 1
            self._pack_ui(0, bit, 0)
            await ClockCycles(self.dut.clk, 2)
            self._pack_ui(1, bit, 0)
            await RisingEdge(self.dut.clk)
            await ReadOnly()
            miso_t = ((miso_t << 1) | (int(self.dut.uo_out.value) & 1)) & 0xFFFFFFFF
            miso_g = ((miso_g << 1) | (int(self.dut.g_uo_out.value) & 1)) & 0xFFFFFFFF
            await ClockCycles(self.dut.clk, 1)
            self._pack_ui(0, bit, 0)
            await ClockCycles(self.dut.clk, 2)
        return miso_t, miso_g

    async def begin(self):
        await self.idle()
        self._pack_ui(0, 0, 0)
        await ClockCycles(self.dut.clk, 3)

    async def end(self):
        await self.idle()

    @staticmethod
    def _cmd(op, lane, addr, data):
        return ((op & 0xF) << 28) | ((lane & 0xF) << 24) | ((addr & 0xFF) << 16) | (data & 0xFFFF)

    async def write(self, lane, addr, data, op=WRITE):
        await self._xfer(self._cmd(op, lane, addr, data))

    async def read_pair(self, lane, addr):
        """READ + settle NOP + trailing NOP. Returns (tapeout, golden) data.

        The conventional result (previous-word reply) is taken from the
        settle-NOP word.  All three captured words per chip are retained in
        last_words_* for lag diagnostics on failure.
        """
        self.last_words_t = []
        self.last_words_g = []
        wt, wg = await self._xfer(self._cmd(READ, lane, addr, 0))
        self.last_words_t.append(wt)
        self.last_words_g.append(wg)
        await ClockCycles(self.dut.clk, 4)  # settle: let both models commit
        wt, wg = await self._xfer(self._cmd(NOP, 0, 0, 0))
        self.last_words_t.append(wt)
        self.last_words_g.append(wg)
        wt2, wg2 = await self._xfer(self._cmd(NOP, 0, 0, 0))
        self.last_words_t.append(wt2)
        self.last_words_g.append(wg2)
        return wt & 0xFFFF, wg & 0xFFFF

    async def write_imem(self, lane, program):
        assert len(program) <= 64
        for i, word in enumerate(program):
            await self.write(lane, i, word, op=WIMEM)
        for i in range(len(program), 64):
            await self.write(lane, i, 0, op=WIMEM)

    async def push_tx(self, lane, byte):
        await self.write(lane, 0x15, byte & 0xFF)

    async def load_lane0(self, program, div=8, psel=0x10, pinmode=0, shift_dir=0):
        """Mirror bench_common.load_lane for lane 0, issued once to both chips."""
        await self.write(0, REG_LCTRL, (shift_dir & 1) << 2)
        await self.write_imem(0, program)
        await self.write(0, REG_DIV, div)
        await self.write(0, REG_PINSEL, psel)
        await self.write(0, REG_PINMODE, pinmode)
        await self.write(0, REG_PC, 0)
        await self.write(0, REG_LCTRL, (shift_dir & 1) << 2)

    async def enable_lane0(self, shift_dir=0):
        flags = ((shift_dir & 1) << 2) | 1
        await self.write(0, REG_LCTRL, flags)


async def run_diff(dut, program, expected_rx, preload=(), div=8, psel=0x10,
                   pinmode=0, shift_dir=0, uio_in=0x02, loopback=0, od_mask=0, stop_pc=None):
    """Reset, load identical lane-0 program into both chips, enable, poll both
    FSTAT RX counts, then pop and compare both RX sequences + final pads.

    Returns (tape_bytes, gold_bytes, t_out, t_oe, g_out, g_oe)."""
    start_clock(dut)
    await reset(dut, od_mask=od_mask, uio_in=uio_in)
    dut.loopback.value = loopback
    dut.uio_in.value = uio_in
    host = DiffHost(dut)
    await host.begin()
    await host.load_lane0(program, div=div, psel=psel, pinmode=pinmode, shift_dir=shift_dir)
    for b in preload:
        await host.push_tx(0, b)
    await host.write(0, REG_CTRL, 1)  # global enable (both chips)
    await host.enable_lane0(shift_dir=shift_dir)

    expected_rx = list(expected_rx)
    ft = fg = None
    for poll in range(400):
        ft, fg = await host.read_pair(0, REG_FSTAT)
        if ((ft >> 4) & 0xF) == len(expected_rx) and ((fg >> 4) & 0xF) == len(expected_rx):
            break
        await ClockCycles(dut.clk, 100)
    else:
        raise AssertionError(
            f"FSTAT RX poll timeout: tapeout={ft:#06x} golden={fg:#06x} "
            f"(rx counts {((ft or 0) >> 4) & 0xF}/{((fg or 0) >> 4) & 0xF}), expected {len(expected_rx)}"
        )
    await ClockCycles(dut.clk, 100)  # settle before popping/pad sampling

    tape_bytes, gold_bytes = [], []
    for _ in range(len(expected_rx)):
        t, g = await host.read_pair(0, REG_RX)
        tape_bytes.append(t & 0xFF)
        gold_bytes.append(g & 0xFF)
    await ClockCycles(dut.clk, 50)
    t_out, t_oe = int(dut.uio_out.value), int(dut.uio_oe.value)
    g_out, g_oe = int(dut.g_uio_out.value), int(dut.g_uio_oe.value)
    if stop_pc is not None:
        for _ in range(2):
            pcs = await host.read_pair(0, REG_PC)
            assert tuple(pcs) == (stop_pc, stop_pc), (pcs, stop_pc)
            status = await host.read_pair(0, 0x02)
            assert all(x & 1 for x in status), status
    await host.end()

    assert tape_bytes == expected_rx, (
        f"tapeout RX mismatch: got {[hex(b) for b in tape_bytes]}, "
        f"expected {[hex(b) for b in expected_rx]}; "
        f"last words t={[hex(w) for w in host.last_words_t]} g={[hex(w) for w in host.last_words_g]}"
    )
    assert gold_bytes == expected_rx, (
        f"golden RX mismatch: got {[hex(b) for b in gold_bytes]}, "
        f"expected {[hex(b) for b in expected_rx]}; "
        f"last words t={[hex(w) for w in host.last_words_t]} g={[hex(w) for w in host.last_words_g]}"
    )
    p_idx, q_idx = psel & 7, (psel >> 4) & 7
    pad_mask = (1 << p_idx) | (1 << q_idx)
    assert (t_out & pad_mask) == (g_out & pad_mask) and (t_oe & pad_mask) == (g_oe & pad_mask), (
        f"final pad mismatch on lane0 pads: tapeout out={t_out:#04x} oe={t_oe:#04x}, "
        f"golden out={g_out:#04x} oe={g_oe:#04x}, mask={pad_mask:#04x}"
    )
    return tape_bytes, gold_bytes, t_out, t_oe, g_out, g_oe


@cocotb.test()
async def test_diff_id_status(dut):
    """Shared-host smoke: ID/FSTAT/ROLEMAP read identically on both chips."""
    start_clock(dut)
    await reset(dut)
    host = DiffHost(dut)
    await host.begin()
    t, g = await host.read_pair(0, REG_ID)
    assert (t, g) == (0x5031, 0x5031), (hex(t), hex(g))
    t, g = await host.read_pair(0, REG_FSTAT)
    assert (t, g) == (0x800, 0x800), (hex(t), hex(g))  # FSTAT bit11 RX-empty
    t, g = await host.read_pair(0, REG_ROLEMAP)
    assert (t, g) == (0, 0), (hex(t), hex(g))
    await host.end()


def prog_basic_loopback():
    p = [
        asm_set(SET_P_LVL, 0),   # 0 P level 0
        asm_set(SET_P_DIR, 1),   # 1 P drive (pad0); Q is looped-back input (pad1)
        asm_pull(True),          # 2 OSR = preload
        asm_out(OUT_P, 1, delay=2),  # 3 L_out: drive bit, hold 3 ticks (sync settle)
        asm_in(IN_Q, 1, delay=1),    # 4 sample looped bit via Q
        asm_jmp(JMP_OSR_NZ, 3),      # 5 loop while OSR count != 0
        asm_push(True),              # 6 ISR -> RX FIFO
        asm_jmp(JMP_ALWAYS, 7),      # 7 spin
    ]
    return p


@cocotb.test()
async def test_diff_basic_loopback(dut):
    """(a) OUT/IN/SET/JMP loopback: byte driven on P is sampled via Q."""
    _, _, t_out, t_oe, _, _ = await run_diff(
        dut, prog_basic_loopback(), [0xA5], preload=[0xA5], div=16,
        psel=pinsel(0, 1), uio_in=0x02, loopback=1,
    )
    # Last bit driven was OSR bit7 of 0xA5 = 1 on P (pad0), still driven.
    assert (t_oe & 1) == 1 and (t_out & 1) == 1, (hex(t_out), hex(t_oe))


def prog_mov_inc_zero_xor():
    return [
        asm_pull(True),                    # 0 OSR = 0x2F (preload)
        asm_mov(MOV_DST_X, MOV_SRC_OSR),   # 1 X = OSR
        asm_mov_inc(MOV_DST_X),            # 2 X = 0x30
        asm_mov_inc(MOV_DST_X),            # 3 X = 0x31
        asm_mov_inc(MOV_DST_X),            # 4 X = 0x32 (INC tracking loop, unrolled)
        asm_mov(MOV_DST_ISR, MOV_SRC_X),   # 5 ISR = X
        asm_push(True),                    # 6 push 0x32
        asm_mov_zero(MOV_DST_Y),           # 7 Y = 0 (ZERO)
        asm_mov(MOV_DST_ISR, MOV_SRC_Y),   # 8 ISR = Y
        asm_push(True),                    # 9 push 0x00
        asm_mov_zero(MOV_DST_X),           # 10 X = 0
        asm_mov_xor_p(MOV_DST_X),          # 11 X ^= P(=1) -> 1
        asm_mov_xor_p(MOV_DST_X),          # 12 X ^= P      -> 0
        asm_mov_xor_p(MOV_DST_X),          # 13 X ^= P      -> 1
        asm_mov(MOV_DST_ISR, MOV_SRC_X),   # 14 ISR = X
        asm_push(True),                    # 15 push 0x01
        asm_mov_zero(MOV_DST_Y),           # 16 Y = 0
        asm_mov_xor_q(MOV_DST_Y),          # 17 Y ^= Q(=1) -> 1 (ext01 XOR_Q)
        asm_mov_xor_q(MOV_DST_Y),          # 18 Y ^= Q      -> 0
        asm_mov(MOV_DST_ISR, MOV_SRC_Y),   # 19 ISR = Y
        asm_push(True),                    # 20 push 0x00
        asm_jmp(JMP_ALWAYS, 21),           # 21 spin
    ]


@cocotb.test()
async def test_diff_mov_inc_zero_xor(dut):
    """(b1) MOV INC / ZERO / XOR_P / XOR_Q with P=Q=1 held by the bench."""
    await run_diff(
        dut, prog_mov_inc_zero_xor(), [0x32, 0x00, 0x01, 0x00],
        preload=[0x2F], div=8, psel=pinsel(0, 1), uio_in=0x03, loopback=0,
    )


def prog_crc_out():
    return [
        asm_set(SET_P_LVL, 0),                    # 0
        asm_set(SET_P_DIR, 1),                    # 1 P drives (OUT_P steps CRC)
        asm_crc_ctl(mask=True, clear=True),       # 2 CRC_CTL ext01: crc=0, mask=1
        asm_pull(True),                           # 3 OSR = preload
        asm_out(OUT_P, 1, delay=1),               # 4 L_bit
        asm_jmp(JMP_OSR_NZ, 4),                   # 5
        asm_mov_crc(MOV_SRC_CRC_TOP8, MOV_DST_X), # 6 X = crc[14:7]
        asm_mov(MOV_DST_ISR, MOV_SRC_X),          # 7
        asm_push(True),                           # 8
        asm_mov_crc(MOV_SRC_CRC_BOT7, MOV_DST_X), # 9 X = {0,crc[6:0]}
        asm_mov(MOV_DST_ISR, MOV_SRC_X),          # 10
        asm_push(True),                           # 11
        asm_mov_crc(MOV_SRC_CRC_LO8, MOV_DST_X),  # 12 X = crc[7:0]
        asm_mov(MOV_DST_ISR, MOV_SRC_X),          # 13
        asm_push(True),                           # 14
        asm_jmp(JMP_ALWAYS, 15),                  # 15 spin
    ]


@cocotb.test()
async def test_diff_crc_out(dut):
    """(b2) CRC clear+mask (ext01), OUT_P stepping, TOP8/BOT7/LO8 readback."""
    # Cross-check the helper encoding against the explicit SPEC encoding.
    assert asm_crc_ctl(mask=True, clear=True) == asm_movx(MOV_DST_CRC_CTL, 0, ext=0b01)
    crc = crc_over(lsb_bits(0xA5))
    expected = [(crc >> 7) & 0xFF, crc & 0x7F, crc & 0xFF]
    await run_diff(
        dut, prog_crc_out(), expected, preload=[0xA5], div=8,
        psel=pinsel(0, 1), uio_in=0x02, loopback=0,
    )


def prog_crc_in_loopback():
    return [
        asm_set(SET_P_LVL, 0),                    # 0
        asm_set(SET_P_DIR, 1),                    # 1 P drives pad0, looped to Q/pad1
        asm_crc_ctl(mask=True, clear=True),       # 2 crc=0, mask=1
        asm_pull(True),                           # 3 OSR = preload
        asm_out(OUT_P, 1, delay=2),               # 4 OUT_P steps CRC with bit
        asm_in(IN_Q, 1, delay=1),                 # 5 IN_Q steps CRC with looped bit
        asm_jmp(JMP_OSR_NZ, 4),                   # 6
        asm_mov_crc(MOV_SRC_CRC_TOP8, MOV_DST_X), # 7
        asm_mov(MOV_DST_ISR, MOV_SRC_X),          # 8
        asm_push(True),                           # 9
        asm_mov_crc(MOV_SRC_CRC_BOT7, MOV_DST_X), # 10
        asm_mov(MOV_DST_ISR, MOV_SRC_X),          # 11
        asm_push(True),                           # 12
        asm_jmp(JMP_ALWAYS, 13),                  # 13 spin
    ]


@cocotb.test()
async def test_diff_crc_in_loopback(dut):
    """(b3) CRC steps on both OUT_P and IN (looped Q) bits, mask on."""
    bits = []
    for b in lsb_bits(0x5A):
        bits += [b, b]  # OUT step then IN step with the same bit
    crc = crc_over(bits)
    expected = [(crc >> 7) & 0xFF, crc & 0x7F]
    await run_diff(
        dut, prog_crc_in_loopback(), expected, preload=[0x5A], div=16,
        psel=pinsel(0, 1), uio_in=0x00, loopback=1,
    )


def prog_crc_mask_preserve():
    ctl_off = asm_movx(MOV_DST_CRC_CTL, 0, ext=0b11)  # mask=0, crc preserved
    ctl_on = asm_movx(MOV_DST_CRC_CTL, 0, ext=0b10)   # mask=1, crc preserved
    assert asm_crc_ctl(mask=False, clear=False) == ctl_off
    assert asm_crc_ctl(mask=True, clear=False) == ctl_on
    return [
        asm_set(SET_P_LVL, 0),                    # 0
        asm_set(SET_P_DIR, 1),                    # 1
        asm_crc_ctl(mask=True, clear=True),       # 2 crc=0, mask=1
        asm_pull(True),                           # 3 OSR = 0x3C (preload 1)
        asm_out(OUT_P, 1, delay=1),               # 4 L_bit1
        asm_jmp(JMP_OSR_NZ, 4),                   # 5
        asm_mov_crc(MOV_SRC_CRC_TOP8, MOV_DST_X), # 6
        asm_mov(MOV_DST_ISR, MOV_SRC_X),          # 7
        asm_push(True),                           # 8 push TOP8 #1
        ctl_off,                                  # 9 mask off (ext11), crc kept
        asm_pull(True),                           # 10 OSR = 0xFF (preload 2)
        asm_out(OUT_P, 1, delay=1),               # 11 masked off: no CRC step
        asm_jmp(JMP_OSR_NZ, 11),                  # 12
        asm_mov_crc(MOV_SRC_CRC_TOP8, MOV_DST_X), # 13
        asm_mov(MOV_DST_ISR, MOV_SRC_X),          # 14
        asm_push(True),                           # 15 push TOP8 #2 (== #1)
        ctl_on,                                   # 16 mask on (ext10), crc kept
        asm_mov_crc(MOV_SRC_CRC_TOP8, MOV_DST_X), # 17
        asm_mov(MOV_DST_ISR, MOV_SRC_X),          # 18
        asm_push(True),                           # 19 push TOP8 #3 (== #1)
        asm_jmp(JMP_ALWAYS, 20),                  # 20 spin
    ]


@cocotb.test()
async def test_diff_crc_mask_preserve(dut):
    """(b4) Mask-off (ext11) OUT bits and mask-on (ext10) preserve CRC."""
    crc = crc_over(lsb_bits(0x3C))
    top = (crc >> 7) & 0xFF
    await run_diff(
        dut, prog_crc_mask_preserve(), [top, top, top], preload=[0x3C, 0xFF],
        div=8, psel=pinsel(0, 1), uio_in=0x02, loopback=0,
    )


def prog_crc_lo_hi():
    return [
        asm_pull(True),                                  # 0 OSR = 0xA5
        asm_mov(MOV_DST_CRC_LO, MOV_SRC_OSR, ext=0),     # 1 crc[7:0] = OSR (ext00, not PC)
        asm_mov_inc(MOV_DST_CRC_LO),                     # 2 crc[7:0] += 1 -> 0xA6
        asm_pull(True),                                  # 3 OSR = 0x3C
        asm_mov(MOV_DST_CRC_HI, MOV_SRC_OSR, ext=0),     # 4 crc[14:8] = OSR[6:0]
        asm_mov_crc(MOV_SRC_CRC_TOP8, MOV_DST_X),        # 5 X = crc[14:7]
        asm_mov(MOV_DST_ISR, MOV_SRC_X),                 # 6
        asm_push(True),                                  # 7
        asm_mov_crc(MOV_SRC_CRC_LO8, MOV_DST_X),         # 8 X = crc[7:0]
        asm_mov(MOV_DST_ISR, MOV_SRC_X),                 # 9
        asm_push(True),                                  # 10
        asm_mov_crc(MOV_SRC_CRC_BOT7, MOV_DST_X),        # 11 X = {0,crc[6:0]}
        asm_mov(MOV_DST_ISR, MOV_SRC_X),                 # 12
        asm_push(True),                                  # 13
        asm_jmp(JMP_ALWAYS, 14),                         # 14 spin
    ]


@cocotb.test()
async def test_diff_crc_lo_hi_load(dut):
    """(b5) CRC_LO/CRC_HI load, INC on CRC_LO, TOP8/LO8/BOT7 readback."""
    crc = ((0x3C & 0x7F) << 8) | 0xA6
    expected = [(crc >> 7) & 0xFF, crc & 0xFF, crc & 0x7F]
    assert expected == [0x79, 0xA6, 0x26]
    await run_diff(
        dut, prog_crc_lo_hi(), expected, preload=[0xA5, 0x3C], div=8,
        psel=pinsel(0, 1), uio_in=0x02, loopback=0,
    )


def prog_mov_pins_roundtrip():
    return [
        asm_set(SET_P_DIR, 1),                     # 0 P output
        asm_set(SET_Q_DIR, 1),                     # 1 Q output
        asm_pull(True),                            # 2 OSR = 0x81
        asm_mov(MOV_DST_X, MOV_SRC_OSR),           # 3 X = OSR
        asm_mov(MOV_DST_Y, MOV_SRC_X),             # 4 Y = X
        asm_mov(MOV_DST_OSR, MOV_SRC_Y),           # 5 OSR = Y (round trip)
        asm_mov(MOV_DST_ISR, MOV_SRC_OSR),         # 6 ISR = OSR
        asm_mov(MOV_DST_PINS, MOV_SRC_ISR),        # 7 P=ISR[0]=1, Q=ISR[1]=0
        asm_push(True),                            # 8 push ISR (0x81)
        asm_mov(MOV_DST_X, MOV_SRC_PINS),          # 9 X = {0,Q,P} from uio_in = 0x01
        asm_mov(MOV_DST_ISR, MOV_SRC_X),           # 10 ISR = X
        asm_push(True),                            # 11 push 0x01
        asm_jmp(JMP_ALWAYS, 12),                   # 12 spin (pins hold P=1,Q=0)
    ]


@cocotb.test()
async def test_diff_mov_pins_roundtrip(dut):
    """(c) MOV to pins drives pads; OSR/ISR/X/Y round trips push correctly."""
    _, _, t_out, t_oe, _, _ = await run_diff(
        dut, prog_mov_pins_roundtrip(), [0x81, 0x01], preload=[0x81], div=8,
        psel=pinsel(0, 1), uio_in=0x01, loopback=0,
    )
    assert (t_oe & 0x3) == 0x3 and (t_out & 0x3) == 0x1, (hex(t_out), hex(t_oe))


def prog_mov_to_pc_high():
    prog = [enc(0)] * 40  # word 0 = JMP always 0 (benign filler if reached)
    prog[0] = asm_pull(True)                       # 0 OSR = 35 (preload 1)
    # SPEC 5.8: with ext=01, source 010 is CRC_LO8 (not X), so stage the
    # target in crc[7:0] first (ext00 MOV CRC_LO), then MOV PC,CRC_LO8.
    prog[1] = asm_mov(MOV_DST_CRC_LO, MOV_SRC_OSR, ext=0)  # 1 crc[7:0] = 35
    prog[2] = asm_mov_to_pc(MOV_SRC_CRC_LO8)       # 2 PC = crc[5:0] = 35 (ext01)
    # 3..34: zero filler, never reached when the long jump works
    prog[35] = asm_pull(True)                      # 35 OSR = 0x5A (preload 2)
    prog[36] = asm_mov(MOV_DST_ISR, MOV_SRC_OSR)   # 36 ISR = OSR
    prog[37] = asm_push(True)                      # 37 push 0x5A
    prog[38] = asm_pull(True)                      # 38 stall on empty TX
    assert len(prog) == 40
    assert prog[2] == enc(5, a=0b101, b=(0b01 << 3) | 0b010)
    return prog


@cocotb.test()
async def test_diff_mov_to_pc_high(dut):
    """(d) MOV-to-PC (fa101 ext01) jumps to word 35 in a 40-word program."""
    await run_diff(
        dut, prog_mov_to_pc_high(), [0x5A], preload=[35, 0x5A], div=8, stop_pc=38,
        psel=pinsel(0, 1), uio_in=0x02, loopback=0,
    )


def prog_pc_wrap():
    prog = [enc(0)] * 64
    prog[0] = asm_pull(True)                       # 0 OSR = 0x5A
    prog[1] = asm_mov(MOV_DST_ISR, MOV_SRC_OSR)    # 1 ISR = OSR
    prog[2] = asm_pull(True)                       # 2 OSR = 63
    prog[3] = asm_mov(MOV_DST_CRC_LO, MOV_SRC_OSR, ext=0)  # 3 crc[7:0] = 63
    prog[4] = asm_mov_to_pc(MOV_SRC_CRC_LO8)       # 4 PC = crc[5:0] = 63
    prog[63] = asm_push(True)                      # 63 PUSH, then PC wraps 63->0
    return prog


@cocotb.test()
async def test_diff_pc_wrap(dut):
    """(e) Fall-through past word 63 wraps PC to 0 (PULL then stalls, harmless)."""
    await run_diff(
        dut, prog_pc_wrap(), [0x5A], preload=[0x5A, 63], div=8, stop_pc=0,
        psel=pinsel(0, 1), uio_in=0x02, loopback=0,
    )
