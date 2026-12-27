"""Pair-lane core engine verification.

The DUT is the modular tapeout RTL in src/tt_um_pairlane.v. Protocol suites
live under verif/<proto>/{test/testcase,models,prog} and share this harness.
"""

import cocotb

from bench_common import (
    JMP,
    disable_lane,
    enable_lane,
    enc,
    open_host,
    reset,
    start_clock,
)
from uart_prog import BIT_115200


@cocotb.test()
async def test_reset_id_and_fifo(dut):
    start_clock(dut)
    await reset(dut)
    host = await open_host(dut)
    assert await host.read(0, 0x00) == 0x5031
    assert await host.read(0, 0x18) == 0
    assert await host.read(1, 0x18) == 0
    assert await host.read(0, 0x03) == 0
    await host.write(0, 0x11, BIT_115200)
    assert await host.read(0, 0x11) == BIT_115200
    for _ in range(4):
        await host.push_tx(0, 0xA5)
    await host.push_tx(0, 0x5A)
    fstat = await host.read(0, 0x17)
    assert fstat & 0xF == 4
    assert (fstat >> 8) & 1 == 1
    assert await host.read(0, 0x15) == 4
    empty = await host.pop_rx(0)
    assert empty == 0
    fstat = await host.read(0, 0x17)
    assert (fstat >> 9) & 1 == 1
    await host.end()


@cocotb.test()
async def test_write_ignored_while_lane_enabled(dut):
    start_clock(dut)
    await reset(dut)
    host = await open_host(dut)
    await host.write_imem(0, [enc(JMP, a=0, b=0)])
    await host.write(0, 0x11, 10)
    await host.write(0, 0x01, 1)
    await enable_lane(host, 0)
    await host.write(0, 0x11, 99)
    assert await host.read(0, 0x11) == 10
    await disable_lane(host, 0)
    await host.write(0, 0x11, 99)
    assert await host.read(0, 0x11) == 99
    await host.end()
