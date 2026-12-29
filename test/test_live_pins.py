"""Compare identical UART/I2C sessions with and without active SPI."""
import cocotb
from cocotb.triggers import FallingEdge,ClockCycles
from cocotb.utils import get_sim_time
from test_concurrency import (load_i2c_lane1,i2c_target,tx_bytes_program,
    BIT_115200,UART_PINSEL_L0,i2c_write_nack_program,DIV_FM,capture_tx_frame,check_frames)
from bench_common import start_clock,reset,open_host,load_lane
from pairlane.programs import build
from pairlane.isa import asm_set,asm_jmp

async def session(dut,paired):
    await reset(dut,od_mask=12,uio_in=0x8c)
    h=await open_host(dut)
    await load_lane(h,0,tx_bytes_program(),BIT_115200,UART_PINSEL_L0)
    await load_i2c_lane1(h,i2c_write_nack_program(),DIV_FM*3)
    await load_lane(h,2,build('spi-mode0').words,3,0x54)
    await load_lane(h,3,[asm_set(1,1),asm_set(0,1),asm_set(0,0),asm_jmp(0,1)],7,0x76)
    for lane,b in [(0,90),(1,160),(1,165),(2,7),(2,165)]:
        await h.push_tx(lane,b)
    for lane,control in [(0,1),(1,5),(3,1)]:
        await h.write(lane,16,control)
    state={}; trace=[]; active=[]; upper=[]
    async def watch():
        while True:
            await FallingEdge(dut.clk)
            oe=int(dut.uio_oe.value); data=int(dut.uio_out.value)
            upper.append((data,oe))
            trace.append((data&15,oe&15,int(dut.uio_in.value)&12))
            if oe&0x30==0x30 and not data&0x10:
                active.append((int(get_sim_time('ps')),data,oe))
    target=cocotb.start_soon(i2c_target(dut,state))
    cap=cocotb.start_soon(capture_tx_frame(dut,BIT_115200,nbytes=1,timeout_bits=40))
    monitor=cocotb.start_soon(watch())
    await h.write(0,1,1)
    await ClockCycles(dut.clk,2450)
    await h.write(2,16,7 if paired else 0)
    await ClockCycles(dut.clk,1100)
    await h.write(2,16,0)
    frames=await cap
    check_frames(frames,BIT_115200,[90])
    await target
    monitor.cancel()
    assert state['bytes']==[(160,0),(165,0)] and not state['violations'] and not state['timeout'],state
    assert len(state['starts'])==len(state['stops'])==1
    if paired:
        assert active and state['starts'][0]<active[0][0]<active[-1][0]<state['stops'][0],state
        assert state['uart_start_ps']<active[0][0]<active[-1][0]<state['uart_start_ps']+10*BIT_115200*16666,state
        bits=[(d>>6)&1 for i,(_,d,oe) in enumerate(active) if i and d&32 and not active[i-1][1]&32]
        assert bits==[int(b) for b in '1010010111111111'],bits
        assert await h.pop_rx(2)==255
        # Check the independent lane 3 output before and after the borrow.
        for window in (upper[2000:2300],upper[-300:]):
            edges=[j for j in range(1,len(window)) if (window[j][0]^window[j-1][0])&64]
            assert len(edges)>20 and {b-a for a,b in zip(edges,edges[1:])}=={7,14}
            assert all((oe&192)==64 for data,oe in window)
    else:
        assert not active
    await h.end()
    return trace

@cocotb.test()
async def three_protocol_pins(dut):
    start_clock(dut)
    reference=await session(dut,False)
    actual=await session(dut,True)
    assert len(actual)==len(reference)
    for i,(a,b) in enumerate(zip(reference,actual)):
        assert a==b,(i,a,b)
    dut._log.info("UART + I2C identical over %d clocks with SPI pairing and release",len(actual))
