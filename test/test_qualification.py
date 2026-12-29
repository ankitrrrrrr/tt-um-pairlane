"""Additional tests for a6ff3c5. No board access."""
import random
import cocotb
from cocotb.triggers import ClockCycles, FallingEdge
from bench_common import start_clock, reset, open_host, enc, JMP, WAIT, IN, OUT, SET, MOV, PULL, PUSH
from isa_util import asm_jmp
from test_differential import run_diff
from replay import vectors

@cocotb.test()
async def address_bounds(dut):
    assert asm_jmp(0,31)==31
    for value in (-1,32,38,63):
        try:
            asm_jmp(0,value)
        except ValueError:
            continue
        raise AssertionError(value)

@cocotb.test()
async def conditional_paths(dut):
    start_clock(dut)
    for high in (0,1):
        await reset(dut,uio_in=0xff if high else 0)
        host=await open_host(dut)
        for lane in range(4):
            # Require a real WAIT stall before presenting the desired input.
            p=[enc(WAIT,1-high),enc(PULL,0,1),enc(MOV,2,0),enc(MOV,3,0)]
            for cond in range(8):
                p.extend([asm_jmp(cond,len(p)+2),enc(SET,0,0)])
            p.extend([enc(OUT,0,0),enc(IN,1,0),asm_jmp(6,23),asm_jmp(7,24)])
            p.extend(enc(SET,0,0,delay=d) for d in range(8))
            p.extend([enc(MOV,1,0),*[enc(PUSH,0,1)]*5,enc(PULL,0,1)])
            for i,word in enumerate(p):
                await host.write(lane,i,word,op=3)
            await host.write(lane,0x12,0x10+0x22*lane)
            await host.push_tx(lane,high)
            await host.write(lane,0x10,1)
        await host.write(0,1,1)
        assert await host.read(0,2)&15==15
        dut.uio_in.value=0 if high else 255
        await ClockCycles(dut.clk,150)
        for lane in range(4):
            assert await host.read(lane,0x14)==37
            assert await host.rx_count(lane)==4
            assert await host.pop_rx(lane)==0
            assert await host.read(lane,0x14)==38
            assert await host.rx_count(lane)==4
        assert await host.read(0,2)&15==15
        await host.end()

def case(seed):
    @cocotb.test(name=f"random_mov_{seed}")
    async def trial(dut):
        rng=random.Random(seed)
        tx=[rng.randrange(256) for _ in range(4)]
        p=[]; expected=[]
        for val in tx:
            p.extend([enc(PULL,0,1),enc(MOV,1,0)])
            for _ in range(rng.randrange(2,9)):
                src=rng.choice([5,6,7])
                p.append(enc(MOV,1,src,delay=rng.randrange(8)))
                val={5:(val+1)&255,6:val^1,7:0}[src]
            p.append(enc(PUSH,0,1)); expected.append(val)
        stop=len(p)
        p.append(enc(PULL,0,1))
        await run_diff(dut,p,expected,preload=tx,div=3,uio_in=1,stop_pc=stop)
    return trial

for seed in range(120,132):
    globals()[f"trial_{seed}"]=case(seed)

@cocotb.test()
async def pair_and_restore(dut):
    start_clock(dut)
    await reset(dut,uio_in=128)
    host=await open_host(dut)
    samples=[]
    async def watch():
        while True:
            await FallingEdge(dut.clk)
            lane=dut.user_project.g_lane[3].u_lane
            samples.append((int(dut.uio_out.value),int(dut.uio_oe.value),
                            int(dut.user_project.gang_active.value),int(lane.pc_q.value),
                            int(lane.tx_count.value),int(lane.rx_count.value)))
    for cmd in vectors():
        if cmd[0]=='start':
            task=cocotb.start_soon(watch())
        elif cmd[0]=='wait':
            await ClockCycles(dut.clk,cmd[1])
        elif cmd[0]=='read':
            assert await host.read(*cmd[1:3])==cmd[3],cmd
        else:
            await host.write(*cmd[1:])
    await host.end()
    task.cancel()
    ix=[i for i,s in enumerate(samples) if s[2]]
    first,last=min(ix),max(ix)
    assert ix==list(range(first,last+1))
    for pin,div in [(0,3),(2,5)]:
        edges=[i for i in range(1,len(samples)) if (samples[i][0]^samples[i-1][0])&(1<<pin)]
        assert len(edges)>50 and edges[0]<first and edges[-1]>last
        assert all(y-x==2*div for x,y in zip(edges,edges[1:]))
    assert all(oe&15==5 and not oe&128 for _,oe,*_ in samples)
    assert len({s[3:] for s in samples[first:last+1]})==1
    assert all(s[4:]==(1,0) for s in samples)
    for group in (samples[:first],samples[last+1:]):
        assert len({s[3] for s in group})>1 and all(s[1]&64 for s in group)
    bits=[]; rising=[]
    for i in ix:
        out,oe=samples[i][:2]
        assert oe&64
        if out&32 and not samples[i-1][0]&32:
            assert oe==0x75 and not out&16
            bits.append((out>>6)&1); rising.append(i)
    assert len(bits)==16
    assert [int(''.join(map(str,bits[j:j+8])),2) for j in (0,8)]==[0xa5,0xff]
    for j in (0,8):
        assert all(rising[k+1]-rising[k]==30 for k in range(j,j+7))
    dut._log.info("Pairing checked %d samples, %d paired clocks, MOSI A5 FF",len(samples),len(ix))
