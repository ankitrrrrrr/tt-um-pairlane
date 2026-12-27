"""SMBus master programs at 100 kHz for the pair-lane ISA (docs/SPEC.md).

Same open-drain I2C pair: P = SCL on uio[0], Q = SDA on uio[1], both open-drain
(PINMODE = 0x03), MSB first (LCTRL bit 2 = 1). No new pads and no SMBus RTL.

Silicon clock-low timeout constant: 35 ms (TIMEOUT_MS = 35).
TIMEOUT_SCALE = 1000  # Programmed limit = 35 ms / 1000 = 35 us.
"""

from pathlib import Path
import sys

_ROOT = Path(__file__).resolve().parents[3]
if str(_ROOT / "test") not in sys.path:
    sys.path.insert(0, str(_ROOT / "test"))

try:
    from bench_common import IN, JMP, MOV, OUT, PULL, PUSH, SET, WAIT, enc
except ImportError:  # cocotb-free fallback so driver/ can assemble without cocotb
    JMP, WAIT, IN, OUT, SET, MOV, PULL, PUSH = range(8)

    def enc(op, a=0, b=0, delay=0, side=0, side_tgt=0):
        return (
            ((op & 7) << 13)
            | ((side & 1) << 12)
            | ((side_tgt & 1) << 11)
            | ((delay & 7) << 8)
            | ((a & 7) << 5)
            | (b & 31)
        )

CLK_HZ = 60_000_000
BIT_HZ = 100_000
BIT_CLOCKS = CLK_HZ // BIT_HZ  # 600 clks = 10 us exact

# Program header timeout scale: silicon spec is 35 ms; scaled regression limit
# is 35 us (TIMEOUT_SCALE = 1000).
TIMEOUT_MS = 35
TIMEOUT_SCALE = 1000
TIMEOUT_US = (TIMEOUT_MS * 1000) // TIMEOUT_SCALE  # 35 us

# Pin map: P = uio[0] (SCL), Q = uio[1] (SDA), both open-drain.
SMBUS_PINSEL = (1 << 4) | 0
SMBUS_PINMODE = 0x03

# Existing host-visible status bytes pushed to RX FIFO by SMBus programs.
STATUS_OK = 0x00
STATUS_NACK = 0x01
STATUS_TIMEOUT = 0xFF

# Divisors producing exact 10 us bit periods at 60 MHz.
DIV_HALF_US = 30   # 0.5 us/tick -> 20 ticks = 10 us/bit (used for timeout loop)
DIV_ONE_US = 60    # 1.0 us/tick -> 10 ticks = 10 us/bit


def smbus_write_program(timeout_scale=TIMEOUT_SCALE):
    """32-word SMBus master write program with scaled clock-low timeout.

    DIV = 30 (0.5 us/tick at 60 MHz). Stretch poll loop is 2 ticks (1.0 us)
    per iteration, so Y = 35_000 // timeout_scale sets a 35 us timeout limit
    at TIMEOUT_SCALE = 1000 (representing the 35 ms silicon constant).

    TX FIFO preload: [timeout_iters, write_count - 1, byte0, byte1, ...].
    Handles Quick (W/R), Send Byte, Write Byte, Write Word, Block Write
    (N = 1..32), Address-NACK (STOP + push 0x01), short clock stretch (< limit),
    and clock-low timeout (> limit -> release P/Q, no another START, push 0x03).
    """
    if timeout_scale <= 0 or (TIMEOUT_MS * 1000) % timeout_scale != 0:
        raise ValueError(f"Unsupported timeout_scale: {timeout_scale}")
    p = [
        enc(SET, a=0b100, b=3),                  # 0: P=1, Q=1 (idle bus released)
        enc(PULL, b=1),                          # 1: Y = timeout iterations (1 us each)
        enc(MOV, a=0b011, b=0b000),              # 2: Y = OSR
        enc(PULL, b=1),                          # 3: X = write_count - 1
        enc(MOV, a=0b010, b=0b000),              # 4: X = OSR
        enc(SET, a=0b010, b=0, delay=7),         # 5: START (SDA=0, hold 4.0 us)
        enc(PULL, b=1),                          # 6: write_loop: pull next byte
        enc(SET, a=0b000, b=0, delay=1),         # 7: bit_fall: SCL=0 (1.0 us)
        enc(OUT, a=0b001, b=1, delay=7),         # 8: SDA bit (4.0 us -> tLOW=5.0 us)
        enc(SET, a=0b000, b=1),                  # 9: SCL=1 release (0.5 us)
        enc(JMP, a=0b100, b=13),                 # 10: stretch_bit: if P==1 -> 13
        enc(JMP, a=0b011, b=10),                 # 11: if Y-- != 0 -> 10 (1.0 us/iter)
        enc(JMP, a=0b000, b=19),                 # 12: timeout -> 19
        enc(JMP, a=0b110, b=7, delay=7),         # 13: tHIGH=5.0 us; OSR!=0 -> 7
        enc(SET, a=0b000, b=0, delay=1),         # 14: ack_slot: SCL=0 (1.0 us)
        enc(SET, a=0b010, b=1, delay=7),         # 15: release SDA (4.0 us -> tLOW=5.0 us)
        enc(SET, a=0b000, b=1),                  # 16: SCL=1 release (0.5 us)
        enc(JMP, a=0b100, b=23),                 # 17: stretch_ack: if P==1 -> 23
        enc(JMP, a=0b011, b=17),                 # 18: if Y-- != 0 -> 17
        enc(SET, a=0b100, b=3),                  # 19: timeout: release P=1, Q=1
        enc(MOV, a=0b001, b=0b011),              # 20: ISR = Y (0xFF after Y-- wrap)
        enc(PUSH, b=0),                          # 21: push status (0x00/0x01/0xFF)
        enc(JMP, a=0b000, b=22),                 # 22: halt (pads released)
        enc(JMP, a=0b101, b=29, delay=7),        # 23: tHIGH=5.0 us; if Q==1 NACK -> 29
        enc(SET, a=0b000, b=0),                  # 24: SCL=0 (0.5 us)
        enc(JMP, a=0b010, b=6),                  # 25: if X-- != 0 -> 6 (next byte)
        enc(SET, a=0b010, b=0, delay=7),         # 26: STOP prep: SDA=0 (4.5 us)
        enc(SET, a=0b000, b=1, delay=7),         # 27: STOP setup: SCL=1 (4.0 us)
        enc(JMP, a=0b000, b=21, side=1, delay=7),  # 28: STOP (Q=1) + tBUF -> PUSH
        enc(IN, a=0b001, b=1),                   # 29: nack: ISR = 0x01 (NACK)
        enc(SET, a=0b000, b=0),                  # 30: SCL=0 before STOP
        enc(JMP, a=0b000, b=26),                 # 31: -> STOP -> PUSH 0x01
    ]
    assert len(p) == 32
    return p


def smbus_receive_program():
    """32-word SMBus Receive Byte program (DIV = 60, 1.0 us/tick).

    TX FIFO preload: [addr_r].
    Wire: START, addr+R, slave ACK, 1 data byte, master NACK, STOP.
    Pushes [data_byte, 0x00] on success or [0x01] on address NACK.
    """
    p = [
        enc(SET, a=0b100, b=3),                  # 0: P=1, Q=1 (idle)
        enc(PULL, b=1),                          # 1: addr+R
        enc(SET, a=0b010, b=0, delay=4),         # 2: START (5 us tHD;STA)
        enc(SET, a=0b000, b=0, delay=1),         # 3: SCL=0 (2 us)
        enc(OUT, a=0b001, b=1, delay=2),         # 4: SDA bit (3 us -> tLOW=5 us)
        enc(SET, a=0b000, b=1),                  # 5: SCL=1 (1 us)
        enc(WAIT, a=0b001, delay=3),             # 6: wait P==1 (4 us -> tHIGH=5 us)
        enc(SET, a=0b000, b=0),                  # 7: SCL=0 (1 us)
        enc(JMP, a=0b110, b=4),                  # 8: OSR_cnt != 0 -> 4 (tLOW=5 us)
        enc(SET, a=0b010, b=1, delay=2),         # 9: ack_slot: Q=1 (3 us -> tLOW=5 us)
        enc(SET, a=0b000, b=1),                  # 10: SCL=1 (1 us)
        enc(WAIT, a=0b001, delay=2),             # 11: wait P==1 (3 us)
        enc(JMP, a=0b101, b=29),                 # 12: tHIGH=5 us; if Q==1 NACK -> 29
        enc(MOV, a=0b001, b=0b010),              # 13: ISR = X (isr_cnt = 8)
        enc(SET, a=0b000, b=0, delay=4),         # 14: read_loop: SCL=0 (5 us tLOW)
        enc(SET, a=0b000, b=1),                  # 15: SCL=1 (1 us)
        enc(WAIT, a=0b001, delay=1),             # 16: wait P==1 (2 us)
        enc(IN, a=0b001, b=1),                   # 17: sample SDA (1 us)
        enc(JMP, a=0b111, b=14),                 # 18: ISR_cnt != 0 -> 14 (tHIGH=5 us)
        enc(PUSH, b=0),                          # 19: push received byte (ISR -> 0)
        enc(SET, a=0b000, b=0, delay=4),         # 20: master NACK: SCL=0 (Q already 1, 5 us)
        enc(SET, a=0b000, b=1),                  # 21: SCL=1 (1 us)
        enc(WAIT, a=0b001, delay=3),             # 22: wait P==1 (4 us -> tHIGH=5 us)
        enc(SET, a=0b000, b=0, delay=1),         # 23: STOP prep: SCL=0 (2 us)
        enc(SET, a=0b010, b=0, delay=2),         # 24: SDA=0 (3 us -> tLOW=5 us)
        enc(SET, a=0b000, b=1, delay=4),         # 25: STOP setup: SCL=1 (5 us tSU;STO)
        enc(JMP, a=0b000, b=27, side=1, delay=4),  # 26: STOP (Q=1) + 5 us tBUF
        enc(PUSH, b=0),                          # 27: push status (0x00 or 0x01)
        enc(JMP, a=0b000, b=28),                 # 28: halt
        enc(IN, a=0b001, b=1),                   # 29: nack: ISR = 0x01
        enc(SET, a=0b000, b=0),                  # 30: SCL=0
        enc(JMP, a=0b000, b=24),                 # 31: -> STOP -> PUSH 0x01
    ]
    assert len(p) == 32
    return p


def smbus_wr_sr_program():
    """31-word SMBus Write + Repeated START + Addr+R program (DIV = 60, 1.0 us/tick).

    TX FIFO preload: [((W - 1) << 4) | 1, write_bytes..., addr_r].
    Executes START, W write bytes, Sr, addr+R, then pushes 0x00 and halts with
    SCL held low (P=0) and SDA released (Q=1) ready for smbus_rd_tail_program.
    On any NACK, issues STOP, releases both pads, and pushes 0x01.
    """
    p = [
        enc(SET, a=0b100, b=3),                  # 0: P=1, Q=1 (idle)
        enc(PULL, b=1),                          # 1: ((W - 1) << 4) | 1
        enc(OUT, a=0b100, b=4),                  # 2: X = W - 1
        enc(OUT, a=0b101, b=4),                  # 3: Y = 1 (Sr pending)
        enc(SET, a=0b010, b=0, delay=4),         # 4: START (5 us tHD;STA)
        enc(SET, a=0b000, b=0),                  # 5: SCL=0 (1 us)
        enc(PULL, b=1),                          # 6: write_loop: pull byte (1 us)
        enc(OUT, a=0b001, b=1, delay=2),         # 7: SDA bit (3 us -> tLOW=5 us)
        enc(SET, a=0b000, b=1),                  # 8: SCL=1 (1 us)
        enc(WAIT, a=0b001, delay=3),             # 9: wait P==1 (4 us -> tHIGH=5 us)
        enc(SET, a=0b000, b=0),                  # 10: SCL=0 (1 us)
        enc(JMP, a=0b110, b=7),                  # 11: OSR_cnt != 0 -> 7 (tLOW=5 us)
        enc(SET, a=0b010, b=1, delay=2),         # 12: ack_slot: Q=1 (3 us -> tLOW=5 us)
        enc(SET, a=0b000, b=1),                  # 13: SCL=1 (1 us)
        enc(WAIT, a=0b001, delay=2),             # 14: wait P==1 (3 us)
        enc(JMP, a=0b101, b=27),                 # 15: tHIGH=5 us; if Q==1 NACK -> 27
        enc(SET, a=0b000, b=0),                  # 16: SCL=0 (1 us)
        enc(JMP, a=0b010, b=6),                  # 17: if X-- != 0 -> 6 (next write byte)
        enc(JMP, a=0b011, b=21),                 # 18: if Y-- != 0 -> 21 (Sr)
        enc(PUSH, b=0),                          # 19: push 0x00 (PHASE1_OK) or 0x01 (NACK)
        enc(JMP, a=0b000, b=20),                 # 20: halt
        enc(SET, a=0b010, b=1, delay=3),         # 21: Sr prep: SDA=1 while SCL=0 (4 us)
        enc(SET, a=0b000, b=1, delay=4),         # 22: Sr setup: SCL=1 (5 us tSU;STA)
        enc(SET, a=0b010, b=0, delay=4),         # 23: Sr: SDA=0 (5 us tHD;STA)
        enc(MOV, a=0b010, b=0b001),              # 24: X = ISR (0, 1 byte addr+R)
        enc(SET, a=0b000, b=0),                  # 25: SCL=0 (1 us)
        enc(JMP, a=0b000, b=6),                  # 26: -> write addr+R (tLOW=6 us, tVD=3 us)
        enc(IN, a=0b001, b=1),                   # 27: nack: ISR = 0x01
        enc(SET, a=0b000, b=0),                  # 28: SCL=0 (1 us)
        enc(SET, a=0b010, b=0, delay=3),         # 29: STOP prep: SDA=0 (4 us -> tLOW=5 us)
        enc(SET, a=0b000, b=1, delay=4),         # 30: STOP setup: SCL=1 (5 us tSU;STO)
        enc(JMP, a=0b000, b=19, side=1, delay=4),  # 31: STOP (Q=1) + tBUF -> PUSH 0x01
    ]
    assert len(p) == 32
    return p


def smbus_rd_tail_program():
    """32-word SMBus Read Tail program (DIV = 60, 1.0 us/tick).

    Entered with SCL=0, SDA=1 after smbus_wr_sr_program.
    TX FIFO preload (2 bytes):
      - Fixed read of R bytes (Read Byte/Word, Process Call, Process Call+PEC):
        [0, R - 1]
      - Block Read (N=1..32):
        [1, 0] (first read byte N is ACKed, copied to Y, and N data bytes follow)
    Master ACKs every read byte except the very last byte, which it NACKs, then
    issues STOP and pushes 0x00.
    """
    p = [
        enc(PULL, b=1),                          # 0: is_block (0 or 1)
        enc(MOV, a=0b010, b=0b000),              # 1: X = OSR (all 8 bits)
        enc(PULL, b=1),                          # 2: R - 1 (0..2)
        enc(MOV, a=0b011, b=0b000),              # 3: Y = OSR (all 8 bits)
        enc(MOV, a=0b001, b=0b010),              # 4: read_byte: ISR = X (isr_cnt = 8)
        enc(SET, a=0b000, b=0, delay=4),         # 5: read_loop: SCL=0 (5 us tLOW)
        enc(SET, a=0b000, b=1),                  # 6: SCL=1 (1 us)
        enc(WAIT, a=0b001, delay=1),             # 7: wait P==1 (2 us)
        enc(IN, a=0b001, b=1),                   # 8: sample SDA (1 us)
        enc(JMP, a=0b111, b=5),                  # 9: ISR_cnt != 0 -> 5 (tHIGH=5 us)
        enc(JMP, a=0b001, b=12),                 # 10: if X==0 (fixed/data byte) -> 12
        enc(JMP, a=0b010, b=23),                 # 11: X-- (1->0) -> 23 (block count N)
        enc(PUSH, b=0),                          # 12: push data byte (ISR -> 0)
        enc(JMP, a=0b011, b=26),                 # 13: if Y-- != 0 -> 26 (ACK)
        enc(SET, a=0b000, b=0),                  # 14: last byte NACK: SCL=0 (1 us)
        enc(SET, a=0b010, b=1, delay=3),         # 15: SDA=1 (tVD=1 us, tLOW=5 us)
        enc(SET, a=0b000, b=1),                  # 16: SCL=1 (1 us)
        enc(WAIT, a=0b001, delay=3),             # 17: wait P==1 (4 us -> tHIGH=5 us)
        enc(SET, a=0b000, b=0, delay=1),         # 18: STOP prep: SCL=0 (2 us)
        enc(SET, a=0b010, b=0, delay=2),         # 19: SDA=0 (tVD=2 us, tLOW=5 us)
        enc(SET, a=0b000, b=1, delay=4),         # 20: STOP setup: SCL=1 (5 us tSU;STO)
        enc(PUSH, b=0, side=1, delay=4),         # 21: STOP (Q=1) + 5 us tBUF + push 0x00
        enc(JMP, a=0b000, b=22),                 # 22: halt
        enc(MOV, a=0b011, b=0b001),              # 23: block count N -> Y
        enc(PUSH, b=0),                          # 24: push N (ISR -> 0)
        enc(JMP, a=0b011, b=26),                 # 25: Y = N - 1 -> ACK count byte
        enc(SET, a=0b000, b=0),                  # 26: send_ack: SCL=0 (1 us)
        enc(SET, a=0b010, b=0, delay=3),         # 27: SDA=0 ACK (tVD=1 us, tLOW=5 us)
        enc(SET, a=0b000, b=1),                  # 28: SCL=1 (1 us)
        enc(WAIT, a=0b001, delay=3),             # 29: wait P==1 (4 us -> tHIGH=5 us)
        enc(SET, a=0b000, b=0),                  # 30: SCL=0 (1 us)
        enc(JMP, a=0b000, b=4, side=1),          # 31: release SDA (Q=1, tVD=1 us) -> 4
    ]
    assert len(p) == 32
    return p
