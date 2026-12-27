"""UART programs for the pair-lane ISA in docs/SPEC.md.

Encodings only. TX is lane 0, Q on uio[0], push-pull, LSB first.
RX is lane 1, P on uio[1], input, LSB first.

Side-set has no data bit, so a side-set writes 1. The two-byte TX program
uses that as the stop bit of the first byte, overlapped with the pull of
the second byte, so the next start is the following tick.
"""

JMP, WAIT, IN, OUT, SET, MOV, PULL, PUSH = range(8)

CLK_HZ = 60_000_000
BIT_9600 = CLK_HZ // 9600          # 6250
BIT_115200 = CLK_HZ // 115200      # 520

# Usual UART-driver rates. DIV is 16 bits, so the bit time has to fit in
# 65535 clocks: slower than 1200 at 60 MHz does not. 9600 and 115200 keep
# the spec's divisors. Every other rate uses the nearest multiple of 4
# clocks, which is what the mid-bit sampler below can hit.
DRIVER_BAUDS = (
    1200, 1800, 2400, 4800, 9600, 19200, 38400,
    57600, 115200, 230400, 460800, 921600,
)

# Lane 0: P is an unused released pad, Q is TX.
TX_PINSEL = (0 << 4) | 2
# Lane 1: P is RX, Q is an unused released pad.
RX_PINSEL = (3 << 4) | 1


def enc(op, a=0, b=0, delay=0, side=0, side_tgt=0):
    return (
        ((op & 7) << 13)
        | ((side & 1) << 12)
        | ((side_tgt & 1) << 11)
        | ((delay & 7) << 8)
        | ((a & 7) << 5)
        | (b & 31)
    )


def tx_bytes_program():
    """One frame per pulled byte. Stop is its own tick, then JMP, then PULL.

    Queued bytes therefore have idle-high ticks between stop and the next
    start. The back-to-back program below is the one with no idle between
    the two frames.
    """
    p = [
        enc(SET, a=0b010, b=1),  # Q level 1 while still an input
        enc(SET, a=0b011, b=1),  # Q direction drive
        enc(PULL, b=1),          # 2: wait for a byte, line stays high
        enc(SET, a=0b010, b=0),  # start
    ]
    p += [enc(OUT, a=0b001, b=1)] * 8
    p.append(enc(SET, a=0b010, b=1))  # stop
    p.append(enc(JMP, a=0b000, b=2))
    assert len(p) <= 32
    return p


def tx_back_to_back_program():
    """Two bytes preloaded. First stop is side-set Q=1 on the pull of byte 2."""
    p = [
        enc(SET, a=0b010, b=1),
        enc(SET, a=0b011, b=1),
        enc(PULL, b=1),
        enc(SET, a=0b010, b=0),
    ]
    p += [enc(OUT, a=0b001, b=1)] * 8
    p.append(enc(PULL, b=1, side=1, side_tgt=0))  # stop + second byte
    p.append(enc(SET, a=0b010, b=0))
    p += [enc(OUT, a=0b001, b=1)] * 8
    p.append(enc(SET, a=0b010, b=1))
    spin = len(p)
    p.append(enc(JMP, a=0b000, b=spin))
    assert len(p) <= 32
    return p


def bit_clocks(baud):
    """Clocks per bit at 60 MHz. Spec rates stay exact. Others are the
    multiple of 4 closest to CLK/baud, so one RX program can sample mid-bit.
    """
    if baud == 9600:
        return BIT_9600
    if baud == 115200:
        return BIT_115200
    exact = CLK_HZ / baud
    down = int(exact // 4) * 4
    up = down + 4
    n = down if abs(down - exact) <= abs(up - exact) else up
    if not 4 <= n <= 0xFFFF:
        raise ValueError(baud)
    return n


def rx_plan(n):
    """Program, DIV, and the preload byte for a bit time of n clocks."""
    if n == BIT_9600:
        return rx_9600_program(), n // 50, 46
    if n == BIT_115200:
        return rx_115200_program(), n // 8, None
    if n % 4 == 0:
        return rx_quarter_program(), n // 4, None
    raise ValueError(n)


def rx_115200_program():
    """DIV = 65 (8 ticks/bit). First data sample is 12 ticks after the
    start-bit WAIT, then every 8 ticks. Stop is sampled 8 ticks after the
    last data bit. A low stop does not push.
    """
    p = [enc(WAIT, a=0b000)]                 # 0 hunt, P == 0
    p.append(enc(JMP, a=0, b=2, delay=7))    # 1
    p.append(enc(JMP, a=0, b=3, delay=2))    # 2
    for i in range(8):
        p.append(enc(IN, a=0b000, b=1, delay=7))
    push = 3 + 8 + 3
    p.append(enc(JMP, a=0b100, b=push))      # stop high -> push
    p.append(enc(WAIT, a=0b001))             # wait until the line is high
    p.append(enc(JMP, a=0, b=0))
    assert len(p) == push
    p.append(enc(PUSH, b=1))
    p.append(enc(JMP, a=0, b=0))
    assert len(p) <= 32
    return p


def rx_quarter_program():
    """Four ticks per bit. DIV = N/4. First data sample is tick 6, which is
    the middle of the first data bit, then every 4 ticks. Stop is tick 38.
    """
    p = [enc(WAIT, a=0b000)]
    p.append(enc(JMP, a=0, b=2, delay=4))
    p += [enc(IN, a=0b000, b=1, delay=3)] * 8
    push = len(p) + 3
    p.append(enc(JMP, a=0b100, b=push))
    p.append(enc(WAIT, a=0b001))
    p.append(enc(JMP, a=0, b=0))
    assert len(p) == push
    p.append(enc(PUSH, b=1))
    p.append(enc(JMP, a=0, b=0))
    assert len(p) <= 32
    return p


def rx_9600_program():
    """DIV = 125 (50 ticks/bit). Y is preloaded with 46 from this lane's
    TX FIFO. The gap loop runs 47 times and, with the MOV and the count
    branch, spaces samples by 50 ticks. First IN is 75 ticks after WAIT.
    """
    p = [
        enc(PULL, b=1),                  # 0 constant 46
        enc(MOV, a=0b011, b=0b000),      # 1 Y = OSR
        enc(WAIT, a=0b000),              # 2 hunt
    ]
    for addr in range(3, 12):
        p.append(enc(JMP, a=0, b=addr + 1, delay=7))
    p.append(enc(JMP, a=0, b=13, delay=1))   # 12
    p.append(enc(IN, a=0b000, b=1))          # 13
    p.append(enc(MOV, a=0b010, b=0b011))     # 14 X = Y
    p.append(enc(JMP, a=0b010, b=15, delay=0))  # 15 X--
    p.append(enc(JMP, a=0b111, b=13))        # 16 ISR count != 0
    p.append(enc(JMP, a=0b100, b=21))        # 17 stop high
    p.append(enc(WAIT, a=0b001))             # 18 line back to idle
    p.append(enc(MOV, a=0b000, b=0b011))     # 19 OSR = Y, count = 8 again
    p.append(enc(JMP, a=0, b=2))             # 20 hunt
    p.append(enc(PUSH, b=1))                 # 21
    p.append(enc(MOV, a=0b000, b=0b011))     # 22 reload count for the next frame
    p.append(enc(JMP, a=0, b=2))
    assert len(p) <= 32
    return p


def tx_parity_program():
    """8E1 and 8O1. Host queues the data byte, then a byte whose bit 0 is
    the parity bit, both before the start. The parity slot is one SET of Q,
    so it is a bit time and not an extra idle. Even and odd share this
    program; only the queued bit changes.
    """
    p = [
        enc(SET, a=0b010, b=1),
        enc(SET, a=0b011, b=1),
        enc(PULL, b=1),
        enc(MOV, a=0b011, b=0b000),       # Y = data
        enc(PULL, b=1),
        enc(MOV, a=0b010, b=0b000),       # X = parity byte
        enc(MOV, a=0b000, b=0b011),       # OSR = data
        enc(JMP, a=0b001, b=20),          # X == 0 -> parity 0
        enc(SET, a=0b010, b=0),           # start
    ]
    p += [enc(OUT, a=0b001, b=1)] * 8
    p += [
        enc(SET, a=0b010, b=1),           # parity 1
        enc(SET, a=0b010, b=1),           # stop
        enc(JMP, a=0, b=2),
        enc(SET, a=0b010, b=0),           # 20 start, parity 0
    ]
    p += [enc(OUT, a=0b001, b=1)] * 8
    p += [
        enc(SET, a=0b010, b=0),           # parity 0
        enc(SET, a=0b010, b=1),           # stop
        enc(JMP, a=0, b=2),
    ]
    assert len(p) == 32, len(p)
    return p


def rx_115200_parity_program():
    """DIV = 65. Same eight data samples as 8N1. The parity pin is sampled
    one bit later, then the stop pin one bit after that. Host preloads the
    expected parity bit (0 or 1) in this lane's TX FIFO. A mismatch does
    not push.
    """
    p = [
        enc(PULL, b=1),
        enc(MOV, a=0b010, b=0b000),       # X = expected parity
        enc(WAIT, a=0b000),
        enc(JMP, a=0, b=4, delay=7),
        enc(JMP, a=0, b=5, delay=2),
    ]
    p += [enc(IN, a=0b000, b=1, delay=7)] * 8
    p += [
        enc(JMP, a=0b100, b=16),          # 13 parity pin
        enc(JMP, a=0b001, b=17, delay=6), # 14 pin was 0, X==0 matches
        enc(JMP, a=0, b=21),              # 15 mismatch
        enc(JMP, a=0b001, b=21, delay=6), # 16 pin was 1, X==0 mismatches
        enc(JMP, a=0b100, b=19),          # 17 stop
        enc(JMP, a=0, b=21),              # 18 low stop
        enc(PUSH, b=1),                   # 19
        enc(JMP, a=0, b=0),
        enc(WAIT, a=0b001),               # 21 idle high, then hunt
        enc(JMP, a=0, b=0),
    ]
    assert len(p) <= 32, len(p)
    return p


def rx_9600_parity_program():
    """DIV = 125. Y is 46, pulled once. Each frame then pulls the expected
    parity byte. Eight data samples match 8N1. The next bit is the parity
    sample. A mismatch waits for idle high and hunts, and does not push.
    """
    p = [
        enc(PULL, b=1),                   # 0 constant 46
        enc(MOV, a=0b011, b=0b000),       # 1 Y = OSR
        enc(PULL, b=1),                   # 2 expected parity, each frame
        enc(WAIT, a=0b000),               # 3 hunt
    ]
    for addr in range(4, 13):
        p.append(enc(JMP, a=0, b=addr + 1, delay=7))
    p += [
        enc(JMP, a=0, b=14, delay=1),     # 13
        enc(IN, a=0b000, b=1),            # 14
        enc(MOV, a=0b010, b=0b011),       # 15 X = Y
        enc(JMP, a=0b010, b=16),          # 16 X--
        enc(JMP, a=0b111, b=14),          # 17 count != 0
        enc(JMP, a=0b100, b=22),          # 18 parity pin
        enc(MOV, a=0b010, b=0b000),       # 19 pin was 0, X = expected
        enc(JMP, a=0b001, b=25),          # 20 match if X == 0
        enc(JMP, a=0, b=28),              # 21 mismatch
        enc(MOV, a=0b010, b=0b000),       # 22 pin was 1
        enc(JMP, a=0b001, b=28),          # 23 mismatch if X == 0
        enc(JMP, a=0, b=25),              # 24
        enc(MOV, a=0b010, b=0b011),       # 25 X = Y, gap to the stop bit
        enc(JMP, a=0b010, b=26),          # 26 X--
        enc(JMP, a=0b100, b=30),          # 27 stop
        enc(WAIT, a=0b001),               # 28 idle high
        enc(JMP, a=0, b=2),               # 29 hunt
        enc(PUSH, b=1),                   # 30
        enc(JMP, a=0, b=2),
    ]
    assert len(p) == 32, len(p)
    return p


def _run(program, start, steps, pin_fn, x=0, y=0, count=0):
    """Tick interpreter for the delay and branch fields the RX programs use."""
    pc = start
    tick = 0
    events = []
    isr_count = count
    for _ in range(steps):
        word = program[pc]
        op = (word >> 13) & 7
        delay = (word >> 8) & 7
        a = (word >> 5) & 7
        b = word & 31
        events.append((tick, pc, op))
        taken_target = None
        if op == JMP and a == 0b010:
            taken = x != 0
            x = (x - 1) & 0xFF
            if taken:
                taken_target = b
        elif op == JMP and a == 0b111:
            if isr_count != 0:
                taken_target = b
        elif op == JMP and a == 0b100:
            if pin_fn(tick):
                taken_target = b
        elif op == JMP and a == 0:
            taken_target = b
        elif op == IN:
            isr_count = max(0, isr_count - 1)
        elif op == WAIT:
            pass
        if taken_target is not None:
            pc = taken_target
        else:
            pc = (pc + 1) % 32
        tick += 1 + delay
    return events


def _check_schedules():
    p = rx_115200_program()
    ev = _run(p, 0, 40, pin_fn=lambda t: True, count=8)
    ins = [t for t, pc, op in ev if op == IN]
    stops = [t for t, pc, op in ev if pc == 11]
    assert ins[:8] == [12 + 8 * i for i in range(8)], ins[:8]
    assert stops[0] == 76, stops

    p = rx_quarter_program()
    ev = _run(p, 0, 20, pin_fn=lambda t: True, count=8)
    ins = [t for t, pc, op in ev if op == IN]
    stops = [t for t, pc, op in ev if pc == 10]
    assert ins[:8] == [6 + 4 * i for i in range(8)], ins[:8]
    assert stops[0] == 38, stops

    for baud in DRIVER_BAUDS:
        n = bit_clocks(baud)
        ppm = abs(CLK_HZ / n - baud) / baud * 1e6
        assert ppm < 20_000, (baud, n, ppm)
        rx_plan(n)

    p = rx_9600_program()
    ev = _run(p, 2, 80, pin_fn=lambda t: True, y=46, count=8)
    # The interpreter above doesn't copy Y into X. Replay with MOV.
    pc = 2
    x = 0
    y = 46
    count = 8
    tick = 0
    ins = []
    stop_tick = None
    for _ in range(800):
        word = p[pc]
        op = (word >> 13) & 7
        delay = (word >> 8) & 7
        a = (word >> 5) & 7
        b = word & 31
        target = None
        if op == IN:
            ins.append(tick)
            count = max(0, count - 1)
        elif op == MOV and a == 0b010 and b == 0b011:
            x = y
        elif op == JMP and a == 0b010:
            if x != 0:
                target = b
            x = (x - 1) & 0xFF
        elif op == JMP and a == 0b111:
            if count != 0:
                target = b
        elif op == JMP and a == 0b100:
            if stop_tick is None:
                stop_tick = tick
            target = b
        elif op == JMP and a == 0:
            target = b
        pc = target if target is not None else (pc + 1) % 32
        tick += 1 + delay
        if stop_tick is not None and len(ins) == 8:
            break
    assert ins[0] == 75, ins
    assert ins == [75 + 50 * i for i in range(8)], ins
    assert stop_tick == 75 + 50 * 8, stop_tick

    _check_parity_schedules()


def _step(program, pc, x, y, osr, count, pin):
    word = program[pc]
    op = (word >> 13) & 7
    delay = (word >> 8) & 7
    a = (word >> 5) & 7
    b = word & 31
    target = None
    kind = None
    if op == IN:
        count = max(0, count - 1)
        kind = "in"
    elif op == MOV and a == 0b010 and b == 0b011:
        x = y
    elif op == MOV and a == 0b010 and b == 0b000:
        x = osr & 0xFF
    elif op == MOV and a == 0b011 and b == 0b000:
        y = osr & 0xFF
    elif op == MOV and a == 0b000 and b == 0b011:
        osr = y & 0xFF
        count = 8
    elif op == JMP and a == 0b010:
        if x != 0:
            target = b
        x = (x - 1) & 0xFF
    elif op == JMP and a == 0b111:
        if count != 0:
            target = b
    elif op == JMP and a == 0b100:
        kind = "pin"
        if pin:
            target = b
    elif op == JMP and a == 0b001:
        if x == 0:
            target = b
    elif op == JMP and a == 0:
        target = b
    elif op == PUSH:
        kind = "push"
    nxt = target if target is not None else (pc + 1) % 32
    return nxt, x, y, osr, count, kind, 1 + delay


def _check_parity_schedules():
    # 115200: start at the successful WAIT. Data at 12+8*i, parity pin at 76,
    # stop pin one bit later.
    p = rx_115200_parity_program()
    pc, x, tick = 2, 1, 0
    ins, pins = [], []
    for _ in range(40):
        pc, x, _, _, _, kind, dt = _step(p, pc, x, 0, 1, 8, pin=1)
        if kind == "in":
            ins.append(tick)
        if kind == "pin":
            pins.append(tick)
        tick += dt
        if len(pins) == 2:
            break
    assert ins == [12 + 8 * i for i in range(8)], ins
    assert pins[0] == 76, pins
    assert pins[1] == 84, pins

    # 9600: start at WAIT. Data at 75+50*i. Parity pin is the old stop tick.
    # Stop pin is one bit later, still inside that bit.
    p = rx_9600_parity_program()
    pc, x, y, osr, count, tick = 3, 0, 46, 1, 8, 0
    ins, pins = [], []
    for _ in range(900):
        pc, x, y, osr, count, kind, dt = _step(p, pc, x, y, osr, count, pin=1)
        if kind == "in":
            ins.append(tick)
        if kind == "pin":
            pins.append(tick)
        tick += dt
        if len(pins) == 2 and len(ins) == 8:
            break
    assert ins == [75 + 50 * i for i in range(8)], ins
    assert pins[0] == 475, pins
    stop_at = pins[1]
    assert 500 <= stop_at <= 550, stop_at


_check_schedules()
