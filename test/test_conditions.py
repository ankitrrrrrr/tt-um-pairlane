"""Sample stall predicates on each lane. Keep operand observations opcode-specific."""
import cocotb
from cocotb.triggers import ClockCycles, FallingEdge
from bench_common import start_clock,reset,open_host,enc,WAIT,SET,PULL,PUSH

@cocotb.test()
async def stall_operands(dut):
    start_clock(dut)
    await reset(dut,uio_in=0)
    h=await open_host(dut)
    p=[enc(SET,2,1),enc(SET,3,1,delay=2),enc(WAIT,1),
       enc(PULL,0,0),*[enc(PUSH,0,0)]*5,enc(PUSH,0,1),enc(PULL,0,1),enc(WAIT,0)]
    for k in range(4):
        await h.write(k,18,16+34*k)
        for i,w in enumerate(p):
            await h.write(k,i,w,op=3)
        await h.write(k,16,1)
    bins=set()
    lanes=[dut.user_project.g_lane[k].u_lane for k in range(4)]
    async def observe():
        while True:
            await FallingEdge(dut.clk)
            for k,lane in enumerate(lanes):
                run=int(lane.run.value)
                delay=int(lane.phase_delay.value)
                op=int(lane.op.value)
                pins=int(lane.wtrue.value)
                block=int(lane.fb.value)&1
                tx=int(lane.tx_empty_w.value)
                rx=int(lane.rx_full_w.value)
                expected=bool(run and not delay and (
                    (op==WAIT and not pins) or (op==PULL and tx and block) or
                    (op==PUSH and rx and block)))
                assert int(lane.exec_stall.value)==expected,(k,op,expected)
                bins.add((k,'run',run))
                if not run: continue
                bins.add((k,'!phase_delay',1-delay))
                if delay or not int(lane.tick.value): continue
                for code,label in [(WAIT,'WAIT'),(PULL,'PULL'),(PUSH,'PUSH')]:
                    bins.add((k,'op_'+label,int(op==code)))
                if op==WAIT: bins.add((k,'!wtrue',1-pins))
                if op==PULL:
                    bins.add((k,'tx_empty',tx))
                    bins.add((k,'pull_block',block))
                if op==PUSH:
                    bins.add((k,'rx_full',rx))
                    bins.add((k,'push_block',block))
    task=cocotb.start_soon(observe())
    await h.write(0,1,1)
    await ClockCycles(dut.clk,16)
    assert int(dut.uio_oe.value)==0xaa and int(dut.uio_out.value)==0xaa
    assert all(int(l.pc_q.value)==2 for l in lanes)
    dut.uio_in.value=0x55
    await ClockCycles(dut.clk,24)
    assert all(int(l.pc_q.value)==9 for l in lanes)
    for k in range(4):
        assert await h.pop_rx(k)==0
        assert await h.read(k,20)==10
        await h.write(k,16,0)
        await h.push_tx(k,0x55)
        await h.write(k,16,1)
        assert await h.read(k,20)==11
        assert await h.read(k,21)==0
    await h.end()
    task.cancel()
    for item in sorted(bins):
        dut._log.info('STALL_BIN %d %s %d',*item)
    assert len(bins)==80,len(bins)

@cocotb.test()
async def reject_imem_aliases(dut):
    start_clock(dut)
    await reset(dut)
    h=await open_host(dut)
    for k in range(4):
        for i in (0,63):
            word=enc(SET,0,1)
            await h.write(k,i,word,op=3)
            for offset in (64,128,192):
                await h.write(k,i+offset,0xffff,op=3)
            await h.write(k,20,i)
            await FallingEdge(dut.clk)
            assert int(dut.user_project.g_lane[k].u_lane.insn.value)==word
    await h.end()

@cocotb.test()
async def q_pad_priority(dut):
    """Exercise each Q request, P/Q alias and lower-lane conflict at the pins."""
    start_clock(dut)
    await reset(dut)
    h=await open_host(dut)
    for k in range(4):
        for i,word in enumerate([enc(SET,2,1),enc(SET,3,1),enc(PULL,0,1)]):
            await h.write(k,i,word,op=3)
        await h.write(k,16,1)
    await h.write(0,1,1)
    await ClockCycles(dut.clk,12)
    # Disable execution to remap. Mapped lanes retain electrical ownership.
    for k in range(4):
        await h.write(k,16,0)
    async def expect(mask):
        await FallingEdge(dut.clk)
        assert int(dut.uio_oe.value)==mask and int(dut.uio_out.value)==mask
    await expect(0)
    mask=0
    for k in range(4):
        p=2*k
        q=p+1
        await h.write(k,18,(p<<4)|p)
        await expect(mask)
        if k:
            # Q requests pad 0, already owned by lane 0 P, which is an input.
            await h.write(k,18,p)
            await expect(mask)
        await h.write(k,18,(q<<4)|p)
        mask|=1<<q
        await expect(mask)
    await h.end()
