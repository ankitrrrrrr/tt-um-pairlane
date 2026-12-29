"""Cycle budgets for a supplied, unstalled instruction path."""
import argparse
from .isa import validate_program

def budget(words, path, div, hz=60_000_000):
    words=validate_program(words)
    if hz<=0 or not 0<=div<=65535:
        raise ValueError("Clock must be positive and DIV must fit 16 bits")
    cycles=0
    for pc in path:
        if not 0<=pc<len(words):
            raise ValueError(f"PC {pc} outside the program")
        cycles+=(1+((words[pc]>>8)&7))*max(1,div)
    return cycles,cycles*1e9/hz

if __name__=='__main__':
    from .programs import build
    from .pulse_reply import program
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('name')
    parser.add_argument('path',help='Comma-separated PC values in execution order')
    parser.add_argument('--div',type=int)
    parser.add_argument('--hz',type=int,default=60_000_000)
    args=parser.parse_args()
    if args.name=='pulse':
        words,div=program(),1
    else:
        p=build(args.name)
        words,div=p.words,p.div
    cycles,ns=budget(words,map(int,args.path.split(',')),div if args.div is None else args.div,args.hz)
    print(f'{cycles} clocks, {ns:.3f} ns excluding stalls')
