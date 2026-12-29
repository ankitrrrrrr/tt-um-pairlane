"""Standalone example. P input and Q output. No host intervention per pulse."""
from .isa import asm_set, asm_wait, asm_jmp, validate_program

def program():
    # Reserve low addresses 1..4 for the long-pulse handler.
    code = [asm_jmp(0,5), asm_wait(0), asm_set(2,1,delay=5),
            asm_set(2,0), asm_jmp(0,6), asm_set(3,1),
            asm_wait(0), asm_wait(1)]
    code += [asm_set(2,0)] * 24
    # Word 32 branches back into the low half of IMEM.
    code += [asm_jmp(4,1), asm_set(2,1,delay=1), asm_set(2,0), asm_jmp(0,6)]
    return validate_program(code)
