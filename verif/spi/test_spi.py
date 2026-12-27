"""Cocotb SPI Master bench suite against docs/SPEC.md (verif/spi)."""

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, ReadOnly

from host_spi import Host
from spi_cases import CASES
from spi_model import run_spi_frames
from spi_prog import (
    IN,
    IN_S,
    JMP,
    JMP_ALWAYS,
    PUSH,
    SET,
    SET_P_DIR,
    SET_P_LVL,
    enc,
    load_program,
    spi_program,
)


def start_clock(dut):
    cocotb.start_soon(Clock(dut.clk, 16666, unit="ps").start())


async def reset(dut):
    dut.ena.value = 1
    dut.ui_in.value = 0b100
    dut.uio_in.value = 0x00
    dut.loopback.value = 0
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 4)
    assert int(dut.uio_oe.value) == 0
    assert int(dut.uio_out.value) == 0
    await ClockCycles(dut.clk, 6)
    dut.rst_n.value = 1
    await ClockCycles(dut.clk, 2)
    assert int(dut.uio_oe.value) == 0
    assert int(dut.uio_out.value) == 0


async def run_case(dut, case):
    await reset(dut)
    host = Host(dut)
    await host.begin()

    prog = spi_program(case["mode"])
    msb_first = case.get("msb_first", True)
    await load_program(host, prog, div=case["div"], msb_first=msb_first)
    await host.push_tx(2, case["mosi_frames"][0])

    shift_dir = 1 if msb_first else 0
    await host.write(2, 0x10, (shift_dir << 2) | (1 << 1) | 1)

    mon_task = cocotb.start_soon(run_spi_frames(dut, case, timeout_clks=1500))
    await host.write(0, 0x01, 1)
    await host.end()

    await mon_task


@cocotb.test()
async def test_spi_gang_smoke(dut):
    """Isolate SPEC.md section 6 gang_next R/S behavior from uio[0] reset arbitration."""
    start_clock(dut)
    await reset(dut)
    host = Host(dut)
    await host.begin()

    await host.write(0, 0x12, (1 << 4) | 0)
    await host.write(1, 0x12, (3 << 4) | 2)

    await host.write_imem(3, [
        enc(SET, a=SET_P_LVL, b=0),
        enc(SET, a=SET_P_DIR, b=1),
        enc(JMP, a=JMP_ALWAYS, b=2),
    ])
    await host.write(3, 0x11, 1)
    await host.write(3, 0x12, (6 << 4) | 5)
    await host.write(0, 0x01, 1)
    await host.write(3, 0x10, 1)
    await host.write(3, 0x10, 0)
    await host.write(0, 0x01, 0)

    dut.uio_in.value = 0x40
    await host.write_imem(2, [
        enc(SET, a=0b101, b=1),
        enc(IN, a=IN_S, b=0),
        enc(PUSH, b=0),
        enc(JMP, a=JMP_ALWAYS, b=3),
    ])
    await host.write(2, 0x11, 1)
    await host.write(2, 0x12, (7 << 4) | 4)
    await host.write(2, 0x10, 0b111)
    await host.write(0, 0x01, 1)
    await host.end()

    await ClockCycles(dut.clk, 20)
    await ReadOnly()
    uio_oe = int(dut.uio_oe.value)
    uio_out = int(dut.uio_out.value)
    await ClockCycles(dut.clk, 1)

    await host.begin()
    rx_val = await host.pop_rx(2)
    await host.end()

    assert (uio_oe >> 5) & 1 == 1, f"R (uio[5]) not driven: uio_oe={hex(uio_oe)}"
    assert (uio_out >> 5) & 1 == 1, f"SET R=1 failed to drive uio_out[5]=1 (uio_out={hex(uio_out)})"
    assert rx_val == 0xFF, f"IN S, 8 with uio_in[6]=1 read {hex(rx_val)} instead of 0xff"


def _by_id(cid):
    return next(c for c in CASES if c["id"] == cid)


@cocotb.test()
async def test_spi_mode0_echo(dut):
    start_clock(dut)
    await run_case(dut, _by_id("spi_mode0_echo"))


@cocotb.test()
async def test_spi_mode1_echo(dut):
    start_clock(dut)
    await run_case(dut, _by_id("spi_mode1_echo"))


@cocotb.test()
async def test_spi_mode2_echo(dut):
    start_clock(dut)
    await run_case(dut, _by_id("spi_mode2_echo"))


@cocotb.test()
async def test_spi_mode3_echo(dut):
    start_clock(dut)
    await run_case(dut, _by_id("spi_mode3_echo"))


@cocotb.test()
async def test_spi_mode0_two_waits_00_ff(dut):
    start_clock(dut)
    for cid in (
        "spi_mode0_6mhz_00_ff",
        "spi_mode0_6mhz_ff_00",
        "spi_mode0_2mhz_00_ff",
        "spi_mode0_2mhz_ff_00",
    ):
        await run_case(dut, _by_id(cid))


@cocotb.test()
async def test_spi_mode0_lsb_first_optional(dut):
    start_clock(dut)
    await run_case(dut, _by_id("spi_mode0_lsb_optional"))
