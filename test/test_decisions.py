"""Directed stimuli for interlocks and independent decision operands."""
import cocotb
from cocotb.triggers import ClockCycles,FallingEdge
from bench_common import start_clock,reset,open_host,enc,MOV,PULL,PUSH,OUT,SET

@cocotb.test()
async def interlocks(dut):
    start_clock(dut)
    for item in range(5):
        await reset(dut)
        h=await open_host(dut)
        if item==4:
            await h.write(0,1,1)
        else:
            await h.write(item,16,1)
        await h.end()
        dut.ui_in.value=0xc4
        await ClockCycles(dut.clk,3)
        assert int(dut.user_project.dft_apply_ok.value)==0
        dut.ui_in.value=4
        await ClockCycles(dut.clk,4)
        await h.begin()
        assert await h.read(0,1)==int(item==4)
        if item<4:
            assert await h.read(item,16)==1
        await h.end()
    await reset(dut)
    h=await open_host(dut)
    for k in range(4): await h.write(k,16,1)
    await h.write(0,1,1)
    await h.end()
    dut.ui_in.value=0xb4
    await ClockCycles(dut.clk,561)
    await FallingEdge(dut.clk)
    assert int(dut.uo_out.value)&2
    dut.ui_in.value=4
    await ClockCycles(dut.clk,4)
    assert not int(dut.uo_out.value)&2

@cocotb.test()
async def host_write_locks(dut):
    start_clock(dut)
    await reset(dut)
    h=await open_host(dut)
    await h.write(0,22,0,op=0)
    await h.write(0,16,1)
    for addr in [20,21,23]:
        await h.write(0,addr,0x3ff)
    assert await h.read(0,20)==0 and await h.read(0,21)==0
    await h.end()
    for level in (5,4,5,4):
        dut.ui_in.value=level
        await ClockCycles(dut.clk,6)
    await h.begin()
    assert await h.read(0,0)==0x5031
    await h.end()

@cocotb.test()
async def side_gates(dut):
    start_clock(dut)
    for side,od in [(0,0),(1,0),(1,2)]:
        await reset(dut)
        h=await open_host(dut)
        for k in [0,1]:
            await h.write(k,18,16+34*k)
            await h.write(k,19,od)
            await h.write(k,0,enc(PULL if k==0 else SET,0,1,side=side,side_tgt=1),op=3)
            await h.write(k,1,enc(PULL,0,1),op=3)
            await h.write(k,16,1)
        await h.write(0,1,1)
        assert await h.read(0,2)&3==3
        assert int(dut.uio_oe.value)&10==(10 if side or od else 0)
        await h.end()

@cocotb.test()
async def full_and_empty_edges(dut):
    start_clock(dut)
    await reset(dut)
    h=await open_host(dut)
    p=[enc(MOV,7,8),enc(OUT,4,1),enc(OUT,5,1),enc(OUT,0,1),
       enc(PULL,0,1,delay=3),*[enc(PUSH)]*4,enc(SET,0,1),enc(PUSH,0,1)]
    for i,w in enumerate(p): await h.write(0,i,w,op=3)
    await h.push_tx(0,1)
    await h.write(0,16,1)
    await h.write(0,1,1)
    assert await h.read(0,20)==10 and await h.rx_count(0)==4
    await h.end()
    await reset(dut)
    h=await open_host(dut)
    await h.write(0,0,enc(PUSH),op=3)
    await h.write(0,1,enc(PULL,0,1),op=3)
    await h.write(0,17,192)
    await h.write(0,16,1)
    await h.write(0,1,1)
    assert await h.pop_rx(0)==0
    assert await h.read(0,23)&0x2f0==0x210
    await h.end()

@cocotb.test()
async def enabled_program_write_is_ignored(dut):
    start_clock(dut)
    await reset(dut)
    h=await open_host(dut)
    await h.write(0,0,enc(PULL,0,1),op=3)
    await h.write(0,16,1)
    await h.write(0,0,enc(SET,1,1),op=3)
    await h.write(0,1,1)
    assert await h.read(0,20)==0 and await h.read(0,2)&1
    await h.end()

@cocotb.test()
async def independent_map_bit(dut):
    from test_dft import reset_dft,set_field,shift_in,apply_pulse
    start_clock(dut)
    await reset_dft(dut,strap=1)
    word=set_field(0,'lane0.q_sel',1)
    word=set_field(word,'lane0.q_dir',1)
    word=set_field(word,'lane0.q_lvl',1)
    for mapped in [0,1]:
        await shift_in(dut,set_field(word,'lane0.mapped',mapped))
        await apply_pulse(dut)
        await FallingEdge(dut.clk)
        assert int(dut.uio_oe.value)==int(dut.uio_out.value)==2*mapped
