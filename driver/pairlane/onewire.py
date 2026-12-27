"""Standard-speed reset and presence detection on open-drain P.

At 60 MHz, DIV=300 gives 5 us/tick. RX bit 7 is the sampled bus level
(0 for presence, 1 for absent). Use a pull-up and start from reset.
"""
from . import isa


def reset_presence():
    def hold(level, ticks):
        return [isa.asm_set(isa.SET_P_LVL, level, delay=min(8, ticks - i) - 1)
                for i in range(0, ticks, 8)]

    # Release after PINMODE configuration, then emit a distinct reset pulse.
    words = hold(1, 8) + hold(0, 104) + hold(1, 14)
    words.append(isa.asm_in(isa.IN_P))
    words += hold(1, 87)  # 510 us total recovery before reporting
    words.append(isa.asm_push())
    words.append(isa.asm_jmp(isa.JMP_ALWAYS, len(words)))
    return isa.validate_program(words)
