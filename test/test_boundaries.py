"""Corner cases. Only memory inspection uses an internal signal."""
import cocotb
from cocotb.triggers import FallingEdge,ClockCycles
from bench_common import start_clock,reset,open_host,enc,SET,WAIT,PULL,PUSH,MOV,IN,OUT

@cocotb.test()
async def all_program_words(dut):
    start_clock(dut)
    await reset(dut)
    h=await open_host(dut)
    for mask in (0,65535,None):
        def pattern(lane,i):
            return 0 if mask is None else (((64*lane+i)*40503)&65535)^mask
        for lane in range(4):
            for i in range(64):
                await h.write(lane,i,pattern(lane,i),op=3)
        for lane in reversed(range(4)):
            for i in reversed(range(64)):
                await h.write(lane,20,i)
                await FallingEdge(dut.clk)
                got=int(dut.user_project.g_lane[lane].u_lane.insn.value)
                assert got==pattern(lane,i),(lane,i,got)
    assert int(dut.uio_oe.value)==0
    await h.end()

@cocotb.test()
async def invalid_lane_access(dut):
    start_clock(dut)
    await reset(dut)
    h=await open_host(dut)
    for lane in range(4):
        await h.write(lane,17,0)
        assert await h.read(lane,17)==1
        await h.push_tx(lane,0x11)
    for lane in range(4,16):
        for addr in range(16,25):
            await h.write(lane,addr,65535)
            assert await h.read(lane,addr)==0
    for lane in range(4):
        assert await h.read(lane,16)==0
        assert await h.read(lane,17)==1
        assert await h.read(lane,23)==0x801
    await h.end()

@cocotb.test()
async def side_set_and_stall(dut):
    start_clock(dut)
    await reset(dut,uio_in=0)
    h=await open_host(dut)
    # Lane 0 drives Q high on stalled WAIT. Lane 1 enables Q on stalled PULL.
    # Lane 2 enables Q on normal execution. Lane 3 ignores directions in OD.
    cases=[[enc(SET,3,1),enc(WAIT,1,side=1),enc(SET,2,0),enc(PULL,0,1)],
           [enc(SET,2,1),enc(PULL,0,1,side=1,side_tgt=1)],
           [enc(SET,2,1,side=1,side_tgt=1),enc(PULL,0,1)],
           [enc(SET,4,3),enc(SET,1,1),enc(SET,3,1),enc(PULL,0,1)]]
    for lane,program in enumerate(cases):
        await h.write(lane,18,16+34*lane)
        if lane==3: await h.write(lane,19,3)
        for i,word in enumerate(program):
            await h.write(lane,i,word,op=3)
        await h.write(lane,16,1)
    await h.write(0,1,1)
    assert await h.read(0,2)&15==15
    assert int(dut.uio_oe.value)==42 and int(dut.uio_out.value)==42
    dut.uio_in.value=1
    await ClockCycles(dut.clk,20)
    assert int(dut.uio_out.value)==40
    assert await h.read(0,20)==3
    await h.end()
