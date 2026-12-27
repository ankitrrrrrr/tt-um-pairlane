"""SPI Master programs (Modes 0-3) for the pair-lane ISA in docs/SPEC.md.

Uses Lane 2 with gang_next=1 (coupled with Lane 3) to control four pads:
  P (Lane 2 P) -> CS_n  (uio[0])
  Q (Lane 2 Q) -> SCLK  (uio[3])
  R (Lane 3 P) -> MOSI  (uio[1])
  S (Lane 3 Q) -> MISO  (uio[2], input)

Every mode uses 5 lane ticks per half-period, so DIV scales the exact SCLK
half-period T = 5 * DIV design clocks:
  - DIV = 1 -> T =  5 clocks -> 6.0 MHz @ 60 MHz clk (5.0 MHz @ 50 MHz)
  - DIV = 3 -> T = 15 clocks -> 2.0 MHz @ 60 MHz clk (1.67 MHz @ 50 MHz)

Uses Y (initialized to 7 from X=7, built via IN P,3 while CS=1) with JMP Y--
so full-duplex OUT R + IN S in the same loop runs 8 bits cleanly even under
a single shared shift_count (SPEC.md section 5.4).
"""

JMP, WAIT, IN, OUT, SET, MOV, PULL, PUSH = range(8)

CLK_HZ = 60_000_000
TICKS_PER_HALF = 5

# Tiny Tapeout SPI Pmod layout on uio[3:0] (matches SPEC.md P=CS, Q=SCLK, R=MOSI, S=MISO)
CS_PIN = 0
MOSI_PIN = 1
MISO_PIN = 2
SCLK_PIN = 3

LANE2_PINSEL = (SCLK_PIN << 4) | CS_PIN
LANE3_PINSEL = (MISO_PIN << 4) | MOSI_PIN

JMP_ALWAYS = 0b000
JMP_Y_DEC = 0b011

IN_S = 0b011
OUT_R = 0b010
OUT_Y = 0b101

SET_P_LVL = 0b000
SET_P_DIR = 0b001
SET_Q_LVL = 0b010
SET_Q_DIR = 0b011

MOV_DST_OSR = 0b000
MOV_DST_X = 0b010
MOV_DST_Y = 0b011
MOV_SRC_ISR = 0b001
MOV_SRC_X = 0b010
MOV_SRC_Y = 0b011


def enc(op, a=0, b=0, delay=0, side=0, side_tgt=0):
    return (
        ((op & 7) << 13)
        | ((side & 1) << 12)
        | ((side_tgt & 1) << 11)
        | ((delay & 7) << 8)
        | ((a & 7) << 5)
        | (b & 31)
    )


def half_period_clocks(div):
    div = 1 if div == 0 else div
    return TICKS_PER_HALF * div


def _init_prefix(cpol):
    # Drive CS=1, SCLK=CPOL, pull preloaded loop count (7) into Y and X, then
    # pull Frame A byte into OSR.
    return [
        enc(SET, a=SET_P_LVL, b=1),
        enc(SET, a=SET_P_DIR, b=1),
        enc(SET, a=SET_Q_LVL, b=cpol),
        enc(SET, a=SET_Q_DIR, b=1),
        enc(PULL, b=1),
        enc(OUT, a=OUT_Y, b=0),
        enc(MOV, a=MOV_DST_X, b=MOV_SRC_Y),
        enc(PULL, b=1),
    ]


def spi_mode0_program():
    """CPOL=0, CPHA=0: idle SCLK=0, sample rising, drive falling."""
    p = _init_prefix(cpol=0)

    for is_second in (False, True):
        if is_second:
            p.append(enc(MOV, a=MOV_DST_OSR, b=MOV_SRC_ISR))
            p.append(enc(MOV, a=MOV_DST_Y, b=MOV_SRC_X))
        base = len(p)
        l_hi = base + 2
        l_next = base + 6
        l_done = base + 8
        p.append(enc(SET, a=SET_P_LVL, b=0))
        p.append(enc(OUT, a=OUT_R, b=1, delay=3))
        p.append(enc(IN, a=IN_S, b=1, delay=4, side=1, side_tgt=0))
        p.append(enc(SET, a=SET_Q_LVL, b=0))
        p.append(enc(JMP, a=JMP_Y_DEC, b=l_next))
        p.append(enc(JMP, a=JMP_ALWAYS, b=l_done, delay=2))
        p.append(enc(OUT, a=OUT_R, b=1))
        p.append(enc(JMP, a=JMP_ALWAYS, b=l_hi, delay=1))
        p.append(enc(SET, a=SET_P_LVL, b=1, delay=4))

    p.append(enc(PUSH, b=0))
    spin = len(p)
    p.append(enc(JMP, a=JMP_ALWAYS, b=spin))
    assert len(p) <= 32, f"Mode 0 too long: {len(p)}"
    return p


def spi_mode1_program():
    """CPOL=0, CPHA=1: idle SCLK=0, drive rising, sample falling."""
    p = _init_prefix(cpol=0)

    for is_second in (False, True):
        if is_second:
            p.append(enc(MOV, a=MOV_DST_OSR, b=MOV_SRC_ISR))
            p.append(enc(MOV, a=MOV_DST_Y, b=MOV_SRC_X))
        base = len(p)
        l_rise = base + 1
        p.append(enc(SET, a=SET_P_LVL, b=0, delay=4))
        p.append(enc(OUT, a=OUT_R, b=1, delay=4, side=1, side_tgt=0))
        p.append(enc(SET, a=SET_Q_LVL, b=0))
        p.append(enc(IN, a=IN_S, b=1))
        p.append(enc(JMP, a=JMP_Y_DEC, b=l_rise, delay=2))
        p.append(enc(SET, a=SET_P_LVL, b=1, delay=4))

    p.append(enc(PUSH, b=0))
    spin = len(p)
    p.append(enc(JMP, a=JMP_ALWAYS, b=spin))
    assert len(p) <= 32, f"Mode 1 too long: {len(p)}"
    return p


def spi_mode2_program():
    """CPOL=1, CPHA=0: idle SCLK=1, sample falling, drive rising."""
    p = _init_prefix(cpol=1)

    for is_second in (False, True):
        if is_second:
            p.append(enc(MOV, a=MOV_DST_OSR, b=MOV_SRC_ISR))
            p.append(enc(MOV, a=MOV_DST_Y, b=MOV_SRC_X))
        base = len(p)
        l_lo = base + 2
        l_next = base + 6
        l_done = base + 8
        p.append(enc(SET, a=SET_P_LVL, b=0))
        p.append(enc(OUT, a=OUT_R, b=1, delay=3))
        p.append(enc(SET, a=SET_Q_LVL, b=0))
        p.append(enc(IN, a=IN_S, b=1, delay=3))
        p.append(enc(JMP, a=JMP_Y_DEC, b=l_next, side=1, side_tgt=0))
        p.append(enc(JMP, a=JMP_ALWAYS, b=l_done, delay=3))
        p.append(enc(OUT, a=OUT_R, b=1))
        p.append(enc(JMP, a=JMP_ALWAYS, b=l_lo, delay=2))
        p.append(enc(SET, a=SET_P_LVL, b=1, delay=4))

    p.append(enc(PUSH, b=0))
    spin = len(p)
    p.append(enc(JMP, a=JMP_ALWAYS, b=spin))
    assert len(p) <= 32, f"Mode 2 too long: {len(p)}"
    return p


def spi_mode3_program():
    """CPOL=1, CPHA=1: idle SCLK=1, drive falling, sample rising."""
    p = _init_prefix(cpol=1)

    for is_second in (False, True):
        if is_second:
            p.append(enc(MOV, a=MOV_DST_OSR, b=MOV_SRC_ISR))
            p.append(enc(MOV, a=MOV_DST_Y, b=MOV_SRC_X))
        base = len(p)
        l_fall = base + 1
        p.append(enc(SET, a=SET_P_LVL, b=0, delay=4))
        p.append(enc(SET, a=SET_Q_LVL, b=0))
        p.append(enc(OUT, a=OUT_R, b=1, delay=3))
        p.append(enc(IN, a=IN_S, b=1, side=1, side_tgt=0))
        p.append(enc(JMP, a=JMP_Y_DEC, b=l_fall, delay=3))
        p.append(enc(SET, a=SET_P_LVL, b=1, delay=4))

    p.append(enc(PUSH, b=0))
    spin = len(p)
    p.append(enc(JMP, a=JMP_ALWAYS, b=spin))
    assert len(p) <= 32, f"Mode 3 too long: {len(p)}"
    return p


MODE_PROGRAMS = {
    0: spi_mode0_program,
    1: spi_mode1_program,
    2: spi_mode2_program,
    3: spi_mode3_program,
}


def spi_program(mode):
    return MODE_PROGRAMS[mode]()


async def load_program(host, program, div, msb_first=True):
    """Apply pin map on Lane 2 + Lane 3, load IMEM on Lane 2, leave ready to enable."""
    await host.write(2, 0x10, 0)
    await host.write(3, 0x10, 0)
    await host.write_imem(2, program)
    await host.write(2, 0x11, div)
    await host.write(2, 0x12, LANE2_PINSEL)
    await host.write(3, 0x12, LANE3_PINSEL)
    await host.write(2, 0x13, 0)
    await host.write(3, 0x13, 0)
    await host.write(2, 0x14, 0)
    await host.write(3, 0x14, 0)
    await host.push_tx(2, 7)
    shift_dir = 1 if msb_first else 0
    await host.write(2, 0x10, (shift_dir << 2) | (1 << 1))
