"""Shared cocotb bench helpers for the pair-lane engine."""

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles

from host_spi import Host

JMP, WAIT, IN, OUT, SET, MOV, PULL, PUSH = range(8)


def enc(op, a=0, b=0, delay=0, side=0, side_tgt=0):
    return (
        ((op & 7) << 13)
        | ((side & 1) << 12)
        | ((side_tgt & 1) << 11)
        | ((delay & 7) << 8)
        | ((a & 7) << 5)
        | (b & 31)
    )


def start_clock(dut):
    cocotb.start_soon(Clock(dut.clk, 16666, unit="ps").start())


async def reset(dut, od_mask=0, uio_in=0x02):
    dut.ena.value = 1
    dut.ui_in.value = 0b100
    dut.uio_in.value = uio_in
    dut.loopback.value = 0
    dut.od_mask.value = od_mask
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 4)
    assert int(dut.uio_oe.value) == 0
    assert int(dut.uio_out.value) == 0
    await ClockCycles(dut.clk, 6)
    dut.rst_n.value = 1
    await ClockCycles(dut.clk, 2)
    assert int(dut.uio_oe.value) == 0
    assert int(dut.uio_out.value) == 0


async def open_host(dut):
    host = Host(dut)
    await host.begin()
    return host


async def load_lane(host, lane, program, div, pinsel, pinmode=0, lctrl=0):
    """Load a lane while it is stopped. PC is writable only then."""
    await host.write(lane, 0x10, lctrl & ~1)
    await host.write_imem(lane, program)
    await host.write(lane, 0x11, div)
    await host.write(lane, 0x12, pinsel)
    await host.write(lane, 0x13, pinmode)
    await host.write(lane, 0x14, 0)


async def enable_lane(host, lane, flags=0):
    await host.write(lane, 0x10, (flags & ~1) | 1)


async def disable_lane(host, lane, flags=0):
    await host.write(lane, 0x10, flags & ~1)
