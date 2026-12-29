"""Identical pin-level checks for ASIC RTL and the archived functional netlist."""
import cocotb
from cocotb.triggers import ClockCycles, FallingEdge
from bench_common import start_clock, reset, open_host, enc, SET,MOV,PUSH,PULL,JMP
from pairlane.programs import build

async def begin(dut):
    start_clock(dut)
    await reset(dut,uio_in=128)
    return await open_host(dut)

async def load(h,lane,words,div,base=0):
    for i,w in enumerate(words,base):
        await h.write(lane,i,w,op=3)
    await h.write(lane,17,div)
    await h.write(lane,18,16+34*lane)

@cocotb.test()
async def upper_half_and_wrap(dut):
    h=await begin(dut)
    for k in range(4):
        # Each active high word increments the byte except the terminal PUSH.
        # Distinct starting addresses distinguish four parallel executions.
        await load(h,k,[enc(MOV,1,5)]*31+[enc(PUSH,0,1)],k+1,32)
        await h.write(k,0,enc(PULL,0,1),op=3)
        await h.write(k,20,32+k)
        await h.write(k,16,1)
    await h.write(0,1,1)
    await ClockCycles(dut.clk,150)
    assert await h.read(0,2)&15==15
    for k in range(4):
        assert await h.read(k,20)==0
        assert await h.rx_count(k)==1
        assert await h.pop_rx(k)==31-k
    await h.end()

@cocotb.test()
async def exchange_on_read_edge(dut):
    h=await begin(dut)
    # Identical instruction/divider and host timing to test_corners.simultaneous_push_pop.
    # The RTL observer confirms the overlap. Check only public results here.
    await load(h,0,[enc(MOV,1,5),enc(PUSH),enc(PUSH),enc(PULL,0,1)],192)
    await h.write(0,16,1)
    await h.write(0,1,1)
    await ClockCycles(dut.clk,384)
    assert await h.pop_rx(0)==1
    assert await h.rx_count(0)==1
    assert await h.pop_rx(0)==0
    assert await h.rx_count(0)==0
    await h.end()

@cocotb.test()
async def borrow_and_release(dut):
    h=await begin(dut)
    pulse=[enc(SET,1,1),enc(SET,0,1,delay=1),enc(SET,0,0),enc(JMP,0,1)]
    for k,div in enumerate((3,5,3,7)):
        await load(h,k,build('spi-mode0').words if k==2 else pulse,div)
    for k,b in [(2,7),(2,165),(3,90)]: await h.push_tx(k,b)
    for k in [0,1,3]: await h.write(k,16,1)
    await h.write(0,1,1)
    await ClockCycles(dut.clk,64)
    trace=[]
    async def sample():
        while True:
            await FallingEdge(dut.clk)
            trace.append((int(dut.uio_out.value),int(dut.uio_oe.value)))
    task=cocotb.start_soon(sample())
    await ClockCycles(dut.clk,256)
    await h.write(2,16,7)
    await ClockCycles(dut.clk,1100)
    assert await h.pop_rx(2)==255
    pc=await h.read(3,20)
    assert pc in (1,2,3)
    await ClockCycles(dut.clk,37)
    assert await h.read(3,20)==pc
    await h.write(2,16,0)
    await ClockCycles(dut.clk,256)
    assert await h.read(3,21)==1
    await h.end()
    task.cancel()
    def edges(bit,data):
        return [i for i in range(1,len(data)) if (data[i][0]^data[i-1][0])&(1<<bit)]
    for pin,period in [(0,6),(2,10)]:
        e=edges(pin,trace)
        assert len(e)>200 and all(b-a==period for a,b in zip(e,e[1:])),pin
    for window in [trace[:230],trace[-230:]]:
        e=edges(6,window)
        assert len(e)>12 and all(b-a==14 for a,b in zip(e,e[1:]))
    assert all(oe&0xcf==0x45 for _,oe in trace)
    rising=[i for i in edges(5,trace) if trace[i][0]&32]
    assert len(rising)==16
    assert all(trace[i][1]==0x75 and not trace[i][0]&16 for i in rising)
    assert [(trace[i][0]>>6)&1 for i in rising]==list(map(int,'1010010111111111'))
    for j in (0,8): assert all(rising[i+1]-rising[i]==30 for i in range(j,j+7))
