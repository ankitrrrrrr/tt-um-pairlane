"""Offline, shared host transaction sequence. All values are integers."""
from pairlane.programs import build
from pairlane.isa import asm_set,asm_jmp

def vectors():
    yield ['read',0,0,0x5031]
    pulse=[asm_set(1,1),asm_set(0,1,delay=1),asm_set(0,0),asm_jmp(0,1)]
    for lane,div in enumerate([3,5,3,7]):
        for i,word in enumerate(build('spi-mode0').words if lane==2 else pulse):
            yield ['write',lane,i,word,3]
        yield ['write',lane,0x11,div]
        yield ['write',lane,0x12,0x10+0x22*lane]
    for lane,data in [(2,7),(2,165),(3,90)]:
        yield ['write',lane,0x15,data]
    for lane in (0,1,3):
        yield ['write',lane,0x10,1]
    yield ['write',0,1,1]
    yield ['wait',64]
    yield ['start']
    yield ['wait',256]
    yield ['write',2,0x10,7]
    yield ['wait',1100]
    yield ['read',2,0x16,255]
    yield ['write',2,0x10,0]
    yield ['wait',256]
    yield ['read',3,0x15,1]

if __name__=='__main__':
    import json
    print(json.dumps(list(vectors()),indent=1))
