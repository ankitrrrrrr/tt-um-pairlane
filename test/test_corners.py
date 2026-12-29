"""Directed tests derived from unhit Verilator points."""
import cocotb
from cocotb.triggers import ClockCycles, FallingEdge
from bench_common import start_clock, reset, open_host, enc, WAIT, IN, OUT, SET, MOV, PULL, PUSH
from test_differential import crc_over

async def setup(dut,words,lane=0,div=1,flags=0,pins=255,tx=()):
    start_clock(dut)
    await reset(dut,uio_in=pins)
    h=await open_host(dut)
    await h.write(lane,17,div)
    await h.write(lane,18,16+34*lane)
    if lane==2:
        await h.write(3,18,0x76)
    for i,w in enumerate(words):
        await h.write(lane,i,w,op=3)
    for b in tx:
        await h.push_tx(lane,b)
    await h.write(lane,16,flags|1)
    await h.write(0,1,1)
    return h

@cocotb.test()
async def simultaneous_push_pop(dut):
    h=await setup(dut,[enc(MOV,1,5),enc(PUSH),enc(PUSH),enc(PULL,0,1)],div=192)
    await ClockCycles(dut.clk,384)
    lane=dut.user_project.g_lane[0].u_lane
    async def coincidence():
        for _ in range(384):
            await FallingEdge(dut.clk)
            if int(lane.n_rx_push.value) and int(lane.rx_pop.value):
                return True
        return False
    task=cocotb.start_soon(coincidence())
    assert await h.pop_rx(0)==1
    assert await task
    assert await h.rx_count(0)==1
    assert await h.pop_rx(0)==0
    assert await h.rx_count(0)==0
    await h.end()

@cocotb.test()
async def extension_and_full_drop(dut):
    p=[]
    for src in [11,13,14,15,13]:
        p.extend([enc(MOV,1,13),enc(MOV,1,src),enc(PUSH)])
    p.append(enc(PULL,0,1))
    h=await setup(dut,p)
    assert await h.rx_count(0)==4
    assert [await h.pop_rx(0) for _ in range(4)]==[0,2,0,0]
    assert await h.read(0,20)==15
    assert await h.rx_count(0)==0
    await h.end()

@cocotb.test()
async def crc_msb_and_clear(dut):
    p=[enc(PULL,0,1),enc(MOV,7,0),enc(OUT,0,0),enc(MOV,1,10),enc(PUSH),
       enc(PULL,0,1),enc(MOV,7,0),enc(MOV,1,10),enc(PUSH),enc(PULL,0,1)]
    h=await setup(dut,p,flags=4,tx=[0xa5,2])
    assert await h.pop_rx(0)==crc_over([int(b) for b in '10100101'])&255
    assert await h.pop_rx(0)==0
    await h.end()

@cocotb.test()
async def unpaired_samples(dut):
    p=[enc(IN,2,1),enc(IN,3,1),enc(PUSH),enc(PULL,0,1)]
    h=await setup(dut,p)
    assert await h.rx_count(0)==1 and await h.pop_rx(0)==0
    await h.end()

@cocotb.test()
async def paired_inputs(dut):
    p=[enc(SET,7,3),enc(SET,6,0),enc(WAIT,4),enc(WAIT,6),enc(WAIT,7),
       enc(IN,2,1),enc(IN,3,1),enc(PUSH),enc(PULL,0,1),enc(OUT,3,1),enc(PULL,0,1)]
    h=await setup(dut,p,lane=2,flags=2,pins=0,tx=[1])
    assert await h.read(2,20)==4
    dut.uio_in.value=192
    await ClockCycles(dut.clk,20)
    assert await h.rx_count(2)==1 and await h.pop_rx(2)==192
    assert int(dut.uio_oe.value)==64
    await h.write(2,16,1)
    assert await h.read(2,16)==3
    await h.end()
