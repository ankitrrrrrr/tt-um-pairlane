"""UART verification on the pair-lane engine.

UART is a program on lane 0 (TX) and lane 1 (RX). Required cases are 8N1 at
9600 and 115200. Concurrent TX and RX is the spec's plus.
"""

from pathlib import Path
import sys

_ROOT = Path(__file__).resolve().parents[4]
for _p in (
    _ROOT / "test",
    Path(__file__).resolve().parents[2] / "models",
    Path(__file__).resolve().parents[2] / "prog",
):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

import cocotb
from cocotb.triggers import ClockCycles

from bench_common import (
    disable_lane,
    enable_lane,
    load_lane,
    open_host,
    reset,
    start_clock,
)
from uart_model import (
    capture_tx_frame,
    check_frames,
    drive_frame,
    drive_level,
    parity_bit,
    set_rx,
)
from uart_prog import (
    BIT_115200,
    BIT_9600,
    DRIVER_BAUDS,
    RX_PINSEL,
    TX_PINSEL,
    bit_clocks,
    rx_115200_parity_program,
    rx_115200_program,
    rx_9600_parity_program,
    rx_9600_program,
    rx_plan,
    tx_back_to_back_program,
    tx_bytes_program,
    tx_parity_program,
)

TX_BYTES = (0x00, 0xFF, 0x55, 0xAA, 0x01, 0x80)


async def load_tx(host, program, div):
    await load_lane(host, 0, program, div, TX_PINSEL)


async def load_rx(host, program, div):
    await host.write_imem(1, program)
    await host.write(1, 0x11, div)
    await host.write(1, 0x12, RX_PINSEL)
    await host.write(1, 0x13, 0)
    await host.write(1, 0x14, 0)
    await host.write(1, 0x10, 0)


async def tx_one(dut, host, byte, n):
    await disable_lane(host, 0)
    await host.write(0, 0x14, 0)
    await host.push_tx(0, byte)
    await enable_lane(host, 0)
    await host.end()
    samples = await capture_tx_frame(dut, n, nbytes=1, timeout_bits=30)
    check_frames(samples, n, [byte])
    await host.begin()
    return samples


async def wait_byte(host, lane, spins=40):
    for _ in range(spins):
        if await host.rx_count(lane):
            return await host.pop_rx(lane)
        await ClockCycles(host.dut.clk, 200)
    raise AssertionError("RX FIFO stayed empty")


async def run_tx_patterns(dut, n):
    await reset(dut)
    host = await open_host(dut)
    await load_tx(host, tx_bytes_program(), n)
    await host.write(0, 0x01, 1)
    for byte in TX_BYTES:
        samples = await tx_one(dut, host, byte, n)
        if byte == 0xFF:
            assert all(oe == 1 for oe, _ in samples)
            assert [val for _, val in samples[:n]] == [0] * n
            assert all(val == 1 for _, val in samples[n:])
    await host.end()


@cocotb.test()
async def test_tx_9600(dut):
    start_clock(dut)
    await run_tx_patterns(dut, BIT_9600)


@cocotb.test()
async def test_tx_115200(dut):
    start_clock(dut)
    await run_tx_patterns(dut, BIT_115200)


async def run_back_to_back(dut, n):
    await reset(dut)
    host = await open_host(dut)
    await load_tx(host, tx_back_to_back_program(), n)
    await host.push_tx(0, 0x55)
    await host.push_tx(0, 0x01)
    await host.write(0, 0x01, 1)
    await enable_lane(host, 0)
    await host.end()
    samples = await capture_tx_frame(dut, n, nbytes=2, timeout_bits=30)
    check_frames(samples, n, [0x55, 0x01])


@cocotb.test()
async def test_tx_back_to_back_9600(dut):
    start_clock(dut)
    await run_back_to_back(dut, BIT_9600)


@cocotb.test()
async def test_tx_back_to_back_115200(dut):
    start_clock(dut)
    await run_back_to_back(dut, BIT_115200)


def rx_setup(n):
    if n == BIT_9600:
        return rx_9600_program(), 125, 46, 1000
    return rx_115200_program(), 65, None, 400


async def arm_rx(host, n):
    program, div, const, arm = rx_setup(n)
    await load_rx(host, program, div)
    if const is not None:
        await host.push_tx(1, const)
    await host.write(0, 0x01, 1)
    await enable_lane(host, 1)
    await host.end()
    set_rx(host.dut, 1)
    return arm


@cocotb.test()
async def test_rx_9600(dut):
    start_clock(dut)
    await reset(dut)
    host = await open_host(dut)
    arm = await arm_rx(host, BIT_9600)
    await drive_frame(dut, 0xA5, BIT_9600, arm=arm)
    await host.begin()
    assert await wait_byte(host, 1) == 0xA5
    await host.end()


@cocotb.test()
async def test_rx_115200(dut):
    start_clock(dut)
    await reset(dut)
    host = await open_host(dut)
    arm = await arm_rx(host, BIT_115200)
    await drive_frame(dut, 0x5A, BIT_115200, arm=arm)
    await host.begin()
    assert await wait_byte(host, 1) == 0x5A
    await host.end()


@cocotb.test()
async def test_rx_midbit_9600(dut):
    start_clock(dut)
    await reset(dut)
    host = await open_host(dut)
    arm = await arm_rx(host, BIT_9600)
    await drive_frame(dut, 0xC3, BIT_9600, dirty=True, arm=arm)
    await host.begin()
    assert await wait_byte(host, 1) == 0xC3
    await host.end()


@cocotb.test()
async def test_rx_midbit_115200(dut):
    start_clock(dut)
    await reset(dut)
    host = await open_host(dut)
    arm = await arm_rx(host, BIT_115200)
    await drive_frame(dut, 0xC3, BIT_115200, dirty=True, arm=arm)
    await host.begin()
    assert await wait_byte(host, 1) == 0xC3
    await host.end()


async def run_framing(dut, n):
    await reset(dut)
    host = await open_host(dut)
    arm = await arm_rx(host, n)
    await drive_frame(dut, 0x11, n, stop=0, arm=arm)
    await drive_level(dut, 1, n * 4)
    await host.begin()
    assert await host.rx_count(1) == 0
    await host.end()
    await drive_frame(dut, 0x22, n, arm=n)
    await host.begin()
    assert await wait_byte(host, 1) == 0x22
    await host.end()


@cocotb.test()
async def test_rx_framing_9600(dut):
    start_clock(dut)
    await run_framing(dut, BIT_9600)


@cocotb.test()
async def test_rx_framing_115200(dut):
    start_clock(dut)
    await run_framing(dut, BIT_115200)


async def run_loopback(dut, n):
    await reset(dut)
    host = await open_host(dut)
    await load_tx(host, tx_bytes_program(), n)
    program, div, const, _arm = rx_setup(n)
    await load_rx(host, program, div)
    if const is not None:
        await host.push_tx(1, const)
    await host.push_tx(0, 0x96)
    dut.loopback.value = 1
    await host.write(0, 0x01, 1)
    await enable_lane(host, 1)
    await enable_lane(host, 0)
    await host.end()
    await capture_tx_frame(dut, n, nbytes=1, timeout_bits=40)
    await host.begin()
    assert await wait_byte(host, 1) == 0x96
    await host.end()


@cocotb.test()
async def test_loopback_9600(dut):
    start_clock(dut)
    await run_loopback(dut, BIT_9600)


@cocotb.test()
async def test_loopback_115200(dut):
    start_clock(dut)
    await run_loopback(dut, BIT_115200)


async def run_overlap(dut, n):
    """Plus: lane 0 transmits while lane 1 receives, starts N/4 apart."""
    await reset(dut)
    host = await open_host(dut)
    await load_tx(host, tx_bytes_program(), n)
    program, div, const, _arm = rx_setup(n)
    await load_rx(host, program, div)
    if const is not None:
        await host.push_tx(1, const)
    await host.push_tx(0, 0x3C)
    await host.write(0, 0x01, 1)
    await enable_lane(host, 1)
    await enable_lane(host, 0)
    await host.end()
    set_rx(dut, 1)
    cap = cocotb.start_soon(capture_tx_frame(dut, n, nbytes=1, timeout_bits=40))
    saw = False
    prev = 1
    for _ in range(40 * n):
        await ClockCycles(dut.clk, 1)
        oe = int(dut.uio_oe.value) & 1
        bit = int(dut.uio_out.value) & 1
        if prev == 1 and bit == 0 and oe == 1:
            saw = True
            break
        prev = bit if oe else 1
    assert saw
    await ClockCycles(dut.clk, n // 4)
    await drive_frame(dut, 0x3C, n, arm=0)
    samples = await cap
    check_frames(samples, n, [0x3C])
    await host.begin()
    assert await wait_byte(host, 1) == 0x3C
    await host.end()


@cocotb.test()
async def test_overlap_115200(dut):
    start_clock(dut)
    await run_overlap(dut, BIT_115200)


@cocotb.test()
async def test_overlap_9600(dut):
    start_clock(dut)
    await run_overlap(dut, BIT_9600)


PARITY_BYTES = (0x00, 0x01, 0xFF, 0x55)
BAUDS = (BIT_9600, BIT_115200)


def parity_rx(n):
    if n == BIT_9600:
        return rx_9600_parity_program(), 125, 46, 1000
    return rx_115200_parity_program(), 65, None, 400


async def tx_parity_one(dut, host, byte, n, kind):
    await disable_lane(host, 0)
    await host.write(0, 0x14, 0)
    await host.push_tx(0, byte)
    await host.push_tx(0, parity_bit(byte, kind))
    await enable_lane(host, 0)
    await host.end()
    samples = await capture_tx_frame(dut, n, nbytes=1, timeout_bits=40, nbits=11)
    check_frames(samples, n, [byte], parity=kind)
    await host.begin()


async def accept_one(dut, host, byte, n, kind, arm, const, flip=False):
    await disable_lane(host, 1)
    await host.write(1, 0x14, 0)
    if const is not None:
        await host.push_tx(1, const)
    await host.push_tx(1, parity_bit(byte, kind))
    await enable_lane(host, 1)
    await host.end()
    await drive_frame(dut, byte, n, arm=arm, parity=kind, flip_parity=flip)
    await host.begin()


@cocotb.test()
async def test_write_parity(dut):
    start_clock(dut)
    for n in BAUDS:
        await reset(dut)
        host = await open_host(dut)
        await load_tx(host, tx_parity_program(), n)
        await host.write(0, 0x01, 1)
        for kind in ("even", "odd"):
            for byte in PARITY_BYTES:
                await tx_parity_one(dut, host, byte, n, kind)
        await host.end()


@cocotb.test()
async def test_read_parity(dut):
    start_clock(dut)
    for n in BAUDS:
        for kind in ("even", "odd"):
            await reset(dut)
            host = await open_host(dut)
            program, div, const, arm = parity_rx(n)
            await load_rx(host, program, div)
            await host.write(0, 0x01, 1)
            for byte in PARITY_BYTES:
                await accept_one(dut, host, byte, n, kind, arm, const)
                assert await wait_byte(host, 1) == byte
            await host.end()


@cocotb.test()
async def test_read_bad_parity(dut):
    """A flipped parity bit pushes nothing. The same byte with the right bit pops."""
    start_clock(dut)
    for n in BAUDS:
        for kind in ("even", "odd"):
            await reset(dut)
            host = await open_host(dut)
            program, div, const, arm = parity_rx(n)
            await load_rx(host, program, div)
            await host.write(0, 0x01, 1)
            await accept_one(dut, host, 0x01, n, kind, arm, const, flip=True)
            assert await host.rx_count(1) == 0
            await accept_one(dut, host, 0x01, n, kind, arm, const, flip=False)
            assert await wait_byte(host, 1) == 0x01
            await host.end()


async def run_mix_parity(dut, n, kind, tx_byte, rx_byte):
    await reset(dut)
    host = await open_host(dut)
    await load_tx(host, tx_parity_program(), n)
    program, div, const, _arm = parity_rx(n)
    await load_rx(host, program, div)
    if const is not None:
        await host.push_tx(1, const)
    await host.push_tx(1, parity_bit(rx_byte, kind))
    await host.push_tx(0, tx_byte)
    await host.push_tx(0, parity_bit(tx_byte, kind))
    await host.write(0, 0x01, 1)
    await enable_lane(host, 1)
    await enable_lane(host, 0)
    await host.end()
    set_rx(dut, 1)
    cap = cocotb.start_soon(
        capture_tx_frame(dut, n, nbytes=1, timeout_bits=40, nbits=11)
    )
    saw = False
    prev = 1
    for _ in range(40 * n):
        await ClockCycles(dut.clk, 1)
        oe = int(dut.uio_oe.value) & 1
        bit = int(dut.uio_out.value) & 1
        if prev == 1 and bit == 0 and oe == 1:
            saw = True
            break
        prev = bit if oe else 1
    assert saw
    await ClockCycles(dut.clk, n // 4)
    await drive_frame(dut, rx_byte, n, arm=0, parity=kind)
    samples = await cap
    check_frames(samples, n, [tx_byte], parity=kind)
    await host.begin()
    assert await wait_byte(host, 1) == rx_byte
    await host.end()


@cocotb.test()
async def test_mix_parity(dut):
    start_clock(dut)
    for n in BAUDS:
        await run_mix_parity(dut, n, "even", 0x01, 0x00)
        await run_mix_parity(dut, n, "odd", 0x01, 0xFF)


async def run_loopback_mode(dut, n, kind, byte):
    await reset(dut)
    host = await open_host(dut)
    if kind is None:
        await load_tx(host, tx_bytes_program(), n)
        program, div, const, _arm = rx_setup(n)
        await load_rx(host, program, div)
        if const is not None:
            await host.push_tx(1, const)
        await host.push_tx(0, byte)
        nbits = 10
    else:
        await load_tx(host, tx_parity_program(), n)
        program, div, const, _arm = parity_rx(n)
        await load_rx(host, program, div)
        if const is not None:
            await host.push_tx(1, const)
        await host.push_tx(1, parity_bit(byte, kind))
        await host.push_tx(0, byte)
        await host.push_tx(0, parity_bit(byte, kind))
        nbits = 11
    dut.loopback.value = 1
    await host.write(0, 0x01, 1)
    await enable_lane(host, 1)
    await enable_lane(host, 0)
    await host.end()
    await capture_tx_frame(dut, n, nbytes=1, timeout_bits=40, nbits=nbits)
    await host.begin()
    assert await wait_byte(host, 1) == byte
    await host.end()


@cocotb.test()
async def test_write_then_read(dut):
    """The write frame ends and the line is idle before the read starts."""
    start_clock(dut)
    for n in BAUDS:
        await reset(dut)
        host = await open_host(dut)
        await load_tx(host, tx_bytes_program(), n)
        await host.write(0, 0x01, 1)
        await tx_one(dut, host, 0x3C, n)
        arm = await arm_rx(host, n)
        await drive_frame(dut, 0x5A, n, arm=arm)
        await host.begin()
        assert await wait_byte(host, 1) == 0x5A
        await host.end()

        await reset(dut)
        host = await open_host(dut)
        await load_tx(host, tx_parity_program(), n)
        program, div, const, arm = parity_rx(n)
        await load_rx(host, program, div)
        await host.write(0, 0x01, 1)
        await tx_parity_one(dut, host, 0x01, n, "even")
        await accept_one(dut, host, 0x00, n, "even", arm, const)
        assert await wait_byte(host, 1) == 0x00
        await host.end()

        await reset(dut)
        host = await open_host(dut)
        await load_tx(host, tx_parity_program(), n)
        await load_rx(host, program, div)
        await host.write(0, 0x01, 1)
        await tx_parity_one(dut, host, 0x00, n, "odd")
        await accept_one(dut, host, 0x01, n, "odd", arm, const)
        assert await wait_byte(host, 1) == 0x01
        await host.end()

        await run_loopback_mode(dut, n, None, 0x3C)
        await run_loopback_mode(dut, n, "even", 0x01)
        await run_loopback_mode(dut, n, "odd", 0x00)


# A polled UART driver writes one character, waits for the frame to finish,
# then writes the next. The line sits idle high between characters. A line
# ends with CR LF. 8N1 is the usual setting; 8E1 is the even-parity setting.
ASCII_LINE = b"Hello\r\n"


async def tx_ascii(dut, host, n, kind=None):
    for ch in ASCII_LINE:
        if kind is None:
            await tx_one(dut, host, ch, n)
        else:
            await tx_parity_one(dut, host, ch, n, kind)


async def rx_ascii(dut, host, n, arm, kind=None, const=None):
    got = []
    for i, ch in enumerate(ASCII_LINE):
        if kind is None:
            await drive_frame(dut, ch, n, arm=arm if i == 0 else n)
            await host.begin()
            got.append(await wait_byte(host, 1))
            await host.end()
        else:
            await accept_one(dut, host, ch, n, kind, arm, const)
            got.append(await wait_byte(host, 1))
    assert bytes(got) == ASCII_LINE


@cocotb.test()
async def test_tx_baud_table(dut):
    """'U' is the driver's baud pattern: 8N1, one bit time per rate."""
    start_clock(dut)
    for baud in DRIVER_BAUDS:
        n = bit_clocks(baud)
        await reset(dut)
        host = await open_host(dut)
        await load_tx(host, tx_bytes_program(), n)
        await host.write(0, 0x01, 1)
        await tx_one(dut, host, ord("U"), n)
        await host.end()


@cocotb.test()
async def test_rx_baud_table(dut):
    start_clock(dut)
    for baud in DRIVER_BAUDS:
        n = bit_clocks(baud)
        await reset(dut)
        host = await open_host(dut)
        program, div, const = rx_plan(n)
        await load_rx(host, program, div)
        if const is not None:
            await host.push_tx(1, const)
        await host.write(0, 0x01, 1)
        await enable_lane(host, 1)
        await host.end()
        await drive_frame(dut, ord("U"), n, arm=n)
        await host.begin()
        assert await wait_byte(host, 1) == ord("U")
        await host.end()


@cocotb.test()
async def test_tx_ascii(dut):
    start_clock(dut)
    for n in BAUDS:
        await reset(dut)
        host = await open_host(dut)
        await load_tx(host, tx_bytes_program(), n)
        await host.write(0, 0x01, 1)
        await tx_ascii(dut, host, n)
        await host.end()


@cocotb.test()
async def test_rx_ascii(dut):
    start_clock(dut)
    for n in BAUDS:
        await reset(dut)
        host = await open_host(dut)
        arm = await arm_rx(host, n)
        await rx_ascii(dut, host, n, arm)


@cocotb.test()
async def test_tx_ascii_even(dut):
    start_clock(dut)
    for n in BAUDS:
        await reset(dut)
        host = await open_host(dut)
        await load_tx(host, tx_parity_program(), n)
        await host.write(0, 0x01, 1)
        await tx_ascii(dut, host, n, kind="even")
        await host.end()


@cocotb.test()
async def test_rx_ascii_even(dut):
    start_clock(dut)
    for n in BAUDS:
        await reset(dut)
        host = await open_host(dut)
        program, div, const, arm = parity_rx(n)
        await load_rx(host, program, div)
        await host.write(0, 0x01, 1)
        await rx_ascii(dut, host, n, arm, kind="even", const=const)
        await host.end()


# ROLE is a host label. The program and PINSEL decide who shifts the byte
# out and who samples the pad. Lane 0 must leave uio[0] before lane 1 takes
# it, because the lower lane keeps a shared pad.
SWAP_MASTER_PINSEL = (0 << 4) | 3
SWAP_SLAVE_PINSEL = (2 << 4) | 1
WRITE_BURST = (0x10, 0x21, 0x32, 0x43)
READ_BURST = (0x54, 0x65, 0x76, 0x87)


async def send_queued(dut, host, lane, n, payload):
    """Host fills the TX FIFO, then the lane shifts every byte."""
    await disable_lane(host, lane)
    await host.write(lane, 0x14, 0)
    for byte in payload:
        await host.push_tx(lane, byte)
    await enable_lane(host, lane)
    await host.end()
    for byte in payload:
        samples = await capture_tx_frame(dut, n, nbytes=1, timeout_bits=40)
        check_frames(samples, n, [byte])
    await host.begin()


async def read_many(dut, host, lane, n, payload, first_arm):
    got = []
    for i, byte in enumerate(payload):
        await host.end()
        await drive_frame(dut, byte, n, arm=first_arm if i == 0 else n)
        await host.begin()
        got.append(await wait_byte(host, lane))
    assert tuple(got) == tuple(payload)


async def mix_concurrent(dut, host, n, pairs):
    """Master writes while the slave reads. Bytes differ, starts N/4 apart."""
    for write_byte, read_byte in pairs:
        await disable_lane(host, 0)
        await host.write(0, 0x14, 0)
        await host.push_tx(0, write_byte)
        await enable_lane(host, 0)
        await host.end()
        set_rx(dut, 1)
        cap = cocotb.start_soon(
            capture_tx_frame(dut, n, nbytes=1, timeout_bits=40)
        )
        saw = False
        prev = 1
        for _ in range(40 * n):
            await ClockCycles(dut.clk, 1)
            oe = int(dut.uio_oe.value) & 1
            bit = int(dut.uio_out.value) & 1
            if prev == 1 and bit == 0 and oe == 1:
                saw = True
                break
            prev = bit if oe else 1
        assert saw
        await ClockCycles(dut.clk, n // 4)
        await drive_frame(dut, read_byte, n, arm=0)
        samples = await cap
        check_frames(samples, n, [write_byte])
        await host.begin()
        assert await wait_byte(host, 1) == read_byte


@cocotb.test()
async def test_multi_write_then_read(dut):
    start_clock(dut)
    for n in BAUDS:
        await reset(dut)
        host = await open_host(dut)
        await load_tx(host, tx_bytes_program(), n)
        program, div, const, arm = rx_setup(n)
        await load_rx(host, program, div)
        await host.write(0, 0x01, 1)
        await send_queued(dut, host, 0, n, WRITE_BURST)
        if const is not None:
            await host.push_tx(1, const)
        await enable_lane(host, 1)
        await read_many(dut, host, 1, n, READ_BURST, arm)
        await host.end()


@cocotb.test()
async def test_multi_read(dut):
    """Slave only. The master pad stays released."""
    start_clock(dut)
    for n in BAUDS:
        await reset(dut)
        host = await open_host(dut)
        arm = await arm_rx(host, n)
        assert int(dut.uio_oe.value) & 1 == 0
        await read_many(dut, host, 1, n, READ_BURST, arm)
        assert int(dut.uio_oe.value) & 1 == 0
        await host.end()


@cocotb.test()
async def test_mix_write_read(dut):
    """Write, read, write, read, then the same pairs overlapped."""
    start_clock(dut)
    pairs = ((0x3C, 0xC3), (0x01, 0x80), (0x55, 0xAA))
    for n in BAUDS:
        await reset(dut)
        host = await open_host(dut)
        await load_tx(host, tx_bytes_program(), n)
        program, div, const, arm = rx_setup(n)
        await load_rx(host, program, div)
        if const is not None:
            await host.push_tx(1, const)
        await host.write(0, 0x01, 1)
        await enable_lane(host, 1)
        for i, (write_byte, read_byte) in enumerate(pairs):
            await send_queued(dut, host, 0, n, (write_byte,))
            await read_many(dut, host, 1, n, (read_byte,), arm if i == 0 else n)
        await mix_concurrent(dut, host, n, pairs)
        await host.end()


def rolemap_word(master, slave):
    return (1 << (2 * master)) | (2 << (2 * slave))


async def run_role(dut, host, n, master, slave, master_pins, slave_pins, writes, reads):
    """The lane that shifts the byte out is labeled master. The lane that
    samples the pad is labeled slave. The label is written before enable.
    """
    program, div, const, arm = rx_setup(n)
    await load_lane(host, slave, program, div, slave_pins)
    await load_lane(host, master, tx_bytes_program(), n, master_pins)
    if const is not None:
        await host.push_tx(slave, const)
    oe = int(dut.uio_oe.value)
    await host.write(master, 0x18, 1)
    await host.write(slave, 0x18, 2)
    assert int(dut.uio_oe.value) == oe
    assert await host.read(master, 0x18) == 1
    assert await host.read(slave, 0x18) == 2
    packed = rolemap_word(master, slave)
    assert await host.read(0, 0x03) == packed
    await host.write(0, 0x03, 0x00FF)
    assert await host.read(0, 0x03) == packed
    await host.write(0, 0x01, 1)
    await enable_lane(host, slave)
    await enable_lane(host, master)
    await host.write(master, 0x18, 2)
    await host.write(slave, 0x18, 1)
    assert await host.read(master, 0x18) == 1
    assert await host.read(slave, 0x18) == 2
    assert await host.read(0, 0x03) == packed
    await disable_lane(host, master)
    await host.write(master, 0x14, 0)
    for byte in writes:
        await host.push_tx(master, byte)
    await enable_lane(host, master)
    for _ in range(40):
        if int(dut.uio_oe.value) & 1:
            break
        await host.read(master, 0x18)
    assert int(dut.uio_oe.value) & 1 == 1
    oe = int(dut.uio_oe.value)
    await host.write(master, 0x18, 2)
    await host.write(slave, 0x18, 1)
    assert await host.read(master, 0x18) == 1
    assert await host.read(slave, 0x18) == 2
    assert int(dut.uio_oe.value) == oe
    await host.end()
    for byte in writes:
        samples = await capture_tx_frame(dut, n, nbytes=1, timeout_bits=40)
        check_frames(samples, n, [byte])
    await host.begin()
    await read_many(dut, host, slave, n, reads, arm)
    await disable_lane(host, master)
    await disable_lane(host, slave)


@cocotb.test()
async def test_master_slave_swap(dut):
    """Lane 0 masters, then the lanes swap and lane 1 masters."""
    start_clock(dut)
    for n in BAUDS:
        await reset(dut)
        host = await open_host(dut)
        await run_role(
            dut, host, n, 0, 1, TX_PINSEL, RX_PINSEL,
            (0xA1, 0xA2), (0xB1, 0xB2),
        )
        await run_role(
            dut, host, n, 1, 0, SWAP_MASTER_PINSEL, SWAP_SLAVE_PINSEL,
            (0xC1, 0xC2), (0xD1, 0xD2),
        )
        await host.end()
