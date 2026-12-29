import cocotb
from bench_common import start_clock,reset,open_host

@cocotb.test()
async def continuous_chip_select(dut):
    start_clock(dut)
    await reset(dut)
    h=await open_host(dut)
    assert await h.read(0,0)==0x5031
    await h._xfer(0x20000000)
    await h.end()
    await h.begin()
    assert await h._xfer(0)==0
    assert await h.read(0,0)==0x5031
    await h.end()

@cocotb.test()
async def chip_select_during_high_clock(dut):
    """Malformed frame. Select with SCK high, then fall before any rising edge."""
    from cocotb.triggers import ClockCycles
    from host_spi import Host
    start_clock(dut)
    await reset(dut)
    for value in (5,1,0,4):
        dut.ui_in.value=value
        await ClockCycles(dut.clk,8)
        assert int(dut.uo_out.value)&1==0
    h=Host(dut)
    await h.begin()
    assert await h.read(0,0)==0x5031
    assert await h.read(0,1)==0
    await h.end()
