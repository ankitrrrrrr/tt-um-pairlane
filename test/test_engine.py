"""Production-port tests for ownership, stalls, live reset and recovery."""
import random

import cocotb
from cocotb.triggers import ClockCycles, FallingEdge, ReadOnly, Timer

from bench_common import (JMP, MOV, PULL, PUSH, SET, disable_lane, enable_lane,
                          enc, load_lane, open_host, reset, start_clock)


@cocotb.test()
async def four_lane_stall_and_arbitration(dut):
    """A stalled lane must not slow its peers. Disabled owners retain pads."""
    start_clock(dut)
    await reset(dut)
    host = await open_host(dut)
    for lane in range(4):
        # Drive P and Q at opposite levels, then stall on an empty FIFO.
        words = [enc(SET, 4, 1 if lane % 2 == 0 else 2),
                 enc(SET, 1, 1), enc(SET, 3, 1), enc(PULL, 0, 1)]
        await load_lane(host, lane, words, (1, 2, 7, 13)[lane],
                        ((2 * lane + 1) << 4) | (2 * lane))
        await enable_lane(host, lane)
    await host.write(0, 1, 1)
    await ClockCycles(dut.clk, 64)
    assert int(dut.uio_oe.value) == 0xff
    assert int(dut.uio_out.value) == 0x99
    assert await host.read(0, 2) == 0x0fff
    # Lane 0 maps both pins to lane 1's P. Lower lane P wins.
    await disable_lane(host, 0)
    await host.write(0, 0x12, 0x22)
    # Host._xfer returns on the CSR write edge, before nonblocking updates.
    await FallingEdge(dut.clk)
    assert int(dut.uio_oe.value) == 0xfc
    assert int(dut.uio_out.value) == 0x9c
    # Releasing ownership by remapping restores lane 1's level.
    assert await host.read(0, 0x12) == 0x22
    await host.write(0, 0x12, 0x10)
    await FallingEdge(dut.clk)
    assert int(dut.uio_out.value) == 0x99
    await host.end()


@cocotb.test()
async def reset_mid_word_and_restart(dut):
    start_clock(dut)
    await reset(dut)
    host = await open_host(dut)
    toggle = [enc(SET, 1, 1), enc(SET, 0, 1), enc(SET, 0, 0), enc(JMP, 0, 1)]
    await load_lane(host, 0, toggle, 1, 0x10)
    await enable_lane(host, 0)
    await host.write(0, 1, 1)
    await ClockCycles(dut.clk, 6)
    assert int(dut.uio_oe.value) == 1
    # Truncate a host WRITE while the lane is active.
    for bit in '0001000000000001':
        dut.ui_in.value = int(bit) << 1
        await ClockCycles(dut.clk, 5)
        dut.ui_in.value = (int(bit) << 1) | 1
        await ClockCycles(dut.clk, 5)
    await FallingEdge(dut.clk)
    dut.rst_n.value = 0
    await Timer(2, unit="ns")
    await ReadOnly()
    assert int(dut.uio_oe.value) == 0
    assert int(dut.uo_out.value) == 0
    await FallingEdge(dut.clk)
    dut.ui_in.value = 4
    await ClockCycles(dut.clk, 5)
    dut.rst_n.value = 1
    await ClockCycles(dut.clk, 4)
    await host.begin()
    assert await host.read(0, 0) == 0x5031
    assert await host.read(0, 2) == 0x0f00
    await load_lane(host, 0, [enc(SET, 2, 1), enc(SET, 3, 1), enc(JMP, 0, 2)], 1, 0x10)
    await enable_lane(host, 0)
    await host.write(0, 1, 1)
    await ClockCycles(dut.clk, 8)
    assert int(dut.uio_oe.value) == int(dut.uio_out.value) == 2
    await host.end()


@cocotb.test()
async def fifo_order_fault_clear_and_reload(dut):
    start_clock(dut)
    await reset(dut)
    host = await open_host(dut)
    words = [enc(PULL, 0, 1), enc(MOV, 1, 0), enc(PUSH, 0, 1), enc(JMP, 0, 0)]
    await load_lane(host, 0, words, 1, 0x10)
    await host.write(0, 1, 1)
    rng = random.Random(0x5031)
    for _ in range(4):
        payload = [rng.randrange(256) for _ in range(4)]
        for byte in payload + [0xaa]:
            await host.push_tx(0, byte)
        assert await host.read(0, 0x17) & 0x50f == 0x504
        await enable_lane(host, 0)
        await ClockCycles(dut.clk, 25)
        assert await host.rx_count(0) == 4
        assert [await host.pop_rx(0) for _ in payload] == payload
        assert await host.pop_rx(0) == 0
        await disable_lane(host, 0)
        assert await host.read(0, 0x17) & 0x300 == 0x300
        await host.write(0, 0x17, 0x300)
        assert await host.read(0, 0x17) == 0x800
    await host.end()
