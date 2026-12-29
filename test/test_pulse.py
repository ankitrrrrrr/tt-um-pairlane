import random
import cocotb
from cocotb.triggers import FallingEdge, ClockCycles
from bench_common import start_clock,reset,open_host,load_lane
from pairlane.pulse_reply import program

@cocotb.test()
async def pulse_width_reply(dut):
    start_clock(dut)
    await reset(dut,uio_in=0)
    h=await open_host(dut)
    await load_lane(h,3,program(),1,0x76)
    await h.write(3,16,1)
    await h.write(0,1,1)
    await h.end()
    await ClockCycles(dut.clk,16)
    rng=random.Random(5031)
    widths=[rng.randint(4,20) for _ in range(32)]+[rng.randint(30,48) for _ in range(32)]
    rng.shuffle(widths)
    for width in widths:
        high=[]
        for cycle in range(70):
            await FallingEdge(dut.clk)
            assert int(dut.uio_oe.value)==0x80
            if int(dut.uio_out.value)&128:
                high.append(cycle)
            dut.uio_in.value=64 if cycle<width else 0
        expected=2 if width<=20 else 6
        assert len(high)==expected and high==list(range(high[0],high[0]+expected)),(width,high)
        assert high[0]>width
