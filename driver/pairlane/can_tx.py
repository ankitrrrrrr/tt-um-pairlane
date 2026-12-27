"""Host-encoded Classical CAN base frame. TXD=P, RXD=Q, external transceiver.
The lane schedules transitions and samples ACK. No arbitration or retransmit.
"""
from itertools import groupby
from . import isa
from .programs import load_builder


def transmit(frame_id, data=b""):
    pack = load_builder("verif/can/models/can_codec.py", "pack_frame")
    frame = pack(frame_id, len(data), data)
    # DIV=30, two ticks per bit. Preload recessive TXD before enabling drive.
    words = [isa.asm_set(isa.SET_P_LVL, 1), isa.asm_set(isa.SET_P_DIR, 1, delay=7)]
    for level, run in groupby(frame.stuffed_sof_to_crc):
        ticks = 2 * len(list(run))
        while ticks:
            n = min(ticks, 8)
            words.append(isa.asm_set(isa.SET_P_LVL, level, delay=n - 1))
            ticks -= n
    # CRC delimiter and first half of ACK. Sample RXD at ACK midpoint,
    # then hold recessive through ACK delimiter and seven EOF bits.
    words += [isa.asm_set(isa.SET_P_LVL, 1, delay=2), isa.asm_in(isa.IN_Q),
              isa.asm_set(isa.SET_P_LVL, 1, delay=7),
              isa.asm_set(isa.SET_P_LVL, 1, delay=7), isa.asm_push(),
              isa.asm_pull()]  # block on empty TX, retaining idle
    return isa.validate_program(words)
