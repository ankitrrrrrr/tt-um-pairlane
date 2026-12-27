"""Independent pull-down model for the reset/presence exchange."""
import cocotb
from cocotb.triggers import ClockCycles, ReadOnly, with_timeout
from cocotb.utils import get_sim_time
from bench_common import enable_lane, load_lane, open_host, reset, start_clock
from pairlane.programs import build


async def exchange(dut, present):
    start_clock(dut)
    await reset(dut, od_mask=1, uio_in=0xff)
    host = await open_host(dut)
    p = build("onewire-reset")
    await load_lane(host, p.lane, p.words, p.div, p.pinsel, p.pinmode)
    await host.write(0, 1, 1)
    await enable_lane(host, 0)
    await host.end()
    # First instruction releases the bus. Observe reset after this idle gap.
    await ClockCycles(dut.clk, 600)
    assert int(dut.uio_oe.value) == 0
    await with_timeout(dut.uio_oe.value_change, 60, "us")
    await ReadOnly()
    assert int(dut.uio_oe.value) == 1 and int(dut.uio_out.value) == 0
    start = get_sim_time(unit="ns")
    await with_timeout(dut.uio_oe.value_change, 600, "us")
    assert 519900 <= get_sim_time(unit="ns") - start <= 520100
    assert int(dut.uio_oe.value) == 0
    await ClockCycles(dut.clk, 30 * 60)
    if present:
        dut.uio_in.value = 0xfe
    await ClockCycles(dut.clk, 120 * 60)
    dut.uio_in.value = 0xff
    await ClockCycles(dut.clk, 375 * 60)
    assert int(dut.uio_oe.value) == 0
    await host.begin()
    assert await host.rx_count(0) == 1
    assert await host.pop_rx(0) == (0 if present else 0x80)
    await host.end()


@cocotb.test()
async def presence(dut):
    await exchange(dut, True)


@cocotb.test()
async def no_device(dut):
    await exchange(dut, False)
