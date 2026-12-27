"""Cocotb RTL verification for SMBus 100 kHz on the fixed pair-lane engine.

Targets the modular tapeout RTL (src/tt_um_pairlane.v + submodules) on the
open-drain I2C pair (uio[0]=SCL, uio[1]=SDA), watching only the pads and the
existing host-visible registers (STATUS 0x02, RX 0x16, FSTAT 0x17).
"""

from pathlib import Path
import sys

_ROOT = Path(__file__).resolve().parents[4]
for _p in (
    _ROOT / "test",
    Path(__file__).resolve().parents[2] / "models",
    Path(__file__).resolve().parents[2] / "prog",
    Path(__file__).resolve().parent,
):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

import cocotb
from cocotb.triggers import ClockCycles

from bench_common import (
    JMP,
    SET,
    disable_lane,
    enable_lane,
    enc,
    load_lane,
    open_host,
    reset,
    start_clock,
)
from smbus_cases import ADDR, CASES, LONG_HOLD_NS, SHORT_HOLD_NS, TIMEOUT_LIMIT_NS
from smbus_model import SmbusResponder, check_smbus_trace, crc8_pec
from smbus_prog import (
    CLK_HZ,
    DIV_HALF_US,
    DIV_ONE_US,
    SMBUS_PINMODE,
    SMBUS_PINSEL,
    STATUS_NACK,
    STATUS_OK,
    STATUS_TIMEOUT,
    TIMEOUT_SCALE,
    TIMEOUT_US,
    smbus_rd_tail_program,
    smbus_receive_program,
    smbus_wr_sr_program,
    smbus_write_program,
)

LANE = 0
LCTRL_MSB = 0x04  # shift_dir = 1 (MSB first)


async def _setup_smbus_lane(dut, program, div, tx_preload):
    await reset(dut, od_mask=0x03, uio_in=0xFF)
    host = await open_host(dut)
    # Pre-set P=1, Q=1 while PINMODE=0 (direction=input, pads released) so
    # enabling open-drain mode never creates a 0->1 glitch on SCL/SDA.
    await load_lane(
        host,
        LANE,
        [enc(SET, a=0b100, b=3), enc(JMP, a=0, b=1)],
        1,
        SMBUS_PINSEL,
        pinmode=0,
        lctrl=LCTRL_MSB,
    )
    await host.write(0, 0x01, 1)  # global enable
    await enable_lane(host, LANE, flags=LCTRL_MSB)
    await ClockCycles(dut.clk, 4)
    await disable_lane(host, LANE, flags=LCTRL_MSB)
    await load_lane(
        host,
        LANE,
        program,
        div,
        SMBUS_PINSEL,
        pinmode=SMBUS_PINMODE,
        lctrl=LCTRL_MSB,
    )
    for b in tx_preload[:4]:
        await host.push_tx(LANE, b)
    return host


async def _feed_and_collect(host, tx_rest, responder, timeout_polls=400):
    """Run lane 0, feed remaining TX chunks on stall, and pop RX bytes until status."""
    rem = list(tx_rest)
    rx = []
    await enable_lane(host, LANE, flags=LCTRL_MSB)
    await host.end()

    for _ in range(timeout_polls):
        await ClockCycles(host.dut.clk, 300)
        await host.begin()
        status = await host.read(0, 0x02)
        while (status >> (12 + LANE)) & 1:
            rx.append(await host.pop_rx(LANE))
            status = await host.read(0, 0x02)
        stalled = (status >> LANE) & 1
        tx_empty = (status >> (8 + LANE)) & 1
        if stalled and tx_empty and rem:
            await disable_lane(host, LANE, flags=LCTRL_MSB)
            chunk = rem[:4]
            rem = rem[4:]
            for b in chunk:
                await host.push_tx(LANE, b)
            await enable_lane(host, LANE, flags=LCTRL_MSB)
            await host.end()
            continue
        await host.end()
        if (not rem) and (responder.saw_stop or (rx and rx[-1] == STATUS_TIMEOUT)):
            break
    else:
        raise AssertionError(f"SMBus transaction did not finish; rx={rx}, rem={rem}")

    # Hold idle briefly so tBUF >= 4.7 us completes and final PUSH 0x00 settles.
    await ClockCycles(host.dut.clk, 400)
    await host.begin()
    status = await host.read(0, 0x02)
    while (status >> (12 + LANE)) & 1:
        rx.append(await host.pop_rx(LANE))
        status = await host.read(0, 0x02)
    await host.end()
    responder.stop()
    await ClockCycles(host.dut.clk, 4)
    return rx


async def _run_write_case(dut, case_id, tx_wire_bytes, responder_kw=None):
    case = next(c for c in CASES if c["id"] == case_id)
    tx_all = [TIMEOUT_US, len(tx_wire_bytes) - 1] + list(tx_wire_bytes)
    host = await _setup_smbus_lane(dut, smbus_write_program(TIMEOUT_SCALE), DIV_HALF_US, tx_all)
    resp = SmbusResponder(dut, target_addr=ADDR, **(responder_kw or {}))
    resp.start()
    rx = await _feed_and_collect(host, tx_all[4:], resp, timeout_polls=900)
    assert len(rx) == 1, rx
    status_byte = rx[0]
    assert (int(dut.uio_oe.value) & 0x03) == 0, "Pads not released after write"
    failures = check_smbus_trace(case, resp.trace, status_byte, timeout_limit_ns=TIMEOUT_LIMIT_NS)
    assert not failures, (case_id, failures)
    if status_byte == STATUS_OK:
        assert resp.rx_bytes == list(tx_wire_bytes[1:])
    return resp, status_byte


async def _run_wr_sr_rd_case(dut, case_id, wr_wire_bytes, rd_payload, block_read=False, nack_addrs=()):
    """Execute Phase 1 (START + wr + Sr + addr+R) and Phase 2 (read bytes + NACK + STOP)."""
    case = next(c for c in CASES if c["id"] == case_id)
    w_cnt = len(wr_wire_bytes) - 1  # addr+W + cmd [+ low, high] -> W - 1
    tx1 = [((w_cnt - 1) << 4) | 1] + list(wr_wire_bytes)
    host = await _setup_smbus_lane(dut, smbus_wr_sr_program(), DIV_ONE_US, tx1)
    resp = SmbusResponder(
        dut,
        target_addr=ADDR,
        read_bytes=list(rd_payload),
        nack_addrs=nack_addrs,
    )
    resp.start()

    # Run Phase 1 without stopping responder.
    rem = list(tx1[4:])
    rx1 = []
    await enable_lane(host, LANE, flags=LCTRL_MSB)
    await host.end()
    for _ in range(400):
        await ClockCycles(host.dut.clk, 300)
        await host.begin()
        status = await host.read(0, 0x02)
        while (status >> (12 + LANE)) & 1:
            rx1.append(await host.pop_rx(LANE))
            status = await host.read(0, 0x02)
        stalled = (status >> LANE) & 1
        tx_empty = (status >> (8 + LANE)) & 1
        if stalled and tx_empty and rem:
            await disable_lane(host, LANE, flags=LCTRL_MSB)
            chunk = rem[:4]
            rem = rem[4:]
            for b in chunk:
                await host.push_tx(LANE, b)
            await enable_lane(host, LANE, flags=LCTRL_MSB)
            await host.end()
            continue
        if rx1 and not rem:
            break
        await host.end()
    else:
        raise AssertionError(f"Phase 1 did not finish; rx1={rx1}")

    assert len(rx1) == 1, rx1
    if rx1[0] == STATUS_NACK:
        await host.end()
        await ClockCycles(host.dut.clk, 400)
        resp.stop()
        await ClockCycles(host.dut.clk, 4)
        assert (int(dut.uio_oe.value) & 0x03) == 0
        failures = check_smbus_trace(case, resp.trace, STATUS_NACK)
        assert not failures, (case_id, failures)
        return [], resp

    assert rx1[0] == STATUS_OK
    # Swap to Phase 2 read-tail program while SCL is held low by Phase 1.
    await disable_lane(host, LANE, flags=LCTRL_MSB)
    await host.write_imem(LANE, smbus_rd_tail_program())
    await host.write(LANE, 0x14, 0)
    if block_read:
        await host.push_tx(LANE, 1)
        await host.push_tx(LANE, 0)
    else:
        await host.push_tx(LANE, 0)
        await host.push_tx(LANE, len(rd_payload) - 1)

    rx2 = await _feed_and_collect(host, [], resp, timeout_polls=1200)
    assert rx2[-1] == STATUS_OK, rx2
    data_got = rx2[:-1]
    assert data_got == list(rd_payload), (data_got, rd_payload)
    assert (int(dut.uio_oe.value) & 0x03) == 0, "Pads not released after STOP"
    failures = check_smbus_trace(case, resp.trace, STATUS_OK)
    assert not failures, (case_id, failures)
    return data_got, resp


@cocotb.test()
async def test_smbus_quick_rw(dut):
    """Quick Command with R/W=0 and R/W=1."""
    start_clock(dut)
    await _run_write_case(dut, "quick_write", [(ADDR << 1) | 0])
    await _run_write_case(dut, "quick_read", [(ADDR << 1) | 1])


@cocotb.test()
async def test_smbus_send_byte(dut):
    start_clock(dut)
    await _run_write_case(dut, "send_byte", [(ADDR << 1) | 0, 0xA5])


@cocotb.test()
async def test_smbus_receive_byte(dut):
    start_clock(dut)
    case = next(c for c in CASES if c["id"] == "receive_byte")
    host = await _setup_smbus_lane(dut, smbus_receive_program(), DIV_ONE_US, [(ADDR << 1) | 1])
    resp = SmbusResponder(dut, target_addr=ADDR, read_bytes=[0x5A])
    resp.start()
    rx = await _feed_and_collect(host, [], resp)
    assert rx == [0x5A, STATUS_OK], rx
    assert (int(dut.uio_oe.value) & 0x03) == 0
    failures = check_smbus_trace(case, resp.trace, STATUS_OK)
    assert not failures, failures


@cocotb.test()
async def test_smbus_write_byte(dut):
    start_clock(dut)
    await _run_write_case(dut, "write_byte", [(ADDR << 1) | 0, 0x12, 0x34])


@cocotb.test()
async def test_smbus_read_byte(dut):
    start_clock(dut)
    await _run_wr_sr_rd_case(
        dut,
        "read_byte",
        [(ADDR << 1) | 0, 0x12, (ADDR << 1) | 1],
        [0x78],
    )


@cocotb.test()
async def test_smbus_write_word(dut):
    start_clock(dut)
    await _run_write_case(dut, "write_word", [(ADDR << 1) | 0, 0x20, 0x34, 0x12])


@cocotb.test()
async def test_smbus_read_word(dut):
    start_clock(dut)
    await _run_wr_sr_rd_case(
        dut,
        "read_word",
        [(ADDR << 1) | 0, 0x20, (ADDR << 1) | 1],
        [0xCD, 0xAB],
    )


@cocotb.test()
async def test_smbus_process_call(dut):
    start_clock(dut)
    await _run_wr_sr_rd_case(
        dut,
        "process_call",
        [(ADDR << 1) | 0, 0x30, 0x11, 0x22, (ADDR << 1) | 1],
        [0x33, 0x44],
    )


@cocotb.test()
async def test_smbus_block_write(dut):
    start_clock(dut)
    await _run_write_case(dut, "block_write_1", [(ADDR << 1) | 0, 0x41, 1, 0x99])
    await _run_write_case(
        dut,
        "block_write_5",
        [(ADDR << 1) | 0, 0x42, 5] + [0x10 + i for i in range(5)],
    )
    await _run_write_case(
        dut,
        "block_write_32",
        [(ADDR << 1) | 0, 0x43, 32] + [(0x80 + i) & 0xFF for i in range(32)],
    )


@cocotb.test()
async def test_smbus_block_read(dut):
    start_clock(dut)
    await _run_wr_sr_rd_case(
        dut,
        "block_read_1",
        [(ADDR << 1) | 0, 0x51, (ADDR << 1) | 1],
        [1, 0xE1],
        block_read=True,
    )
    await _run_wr_sr_rd_case(
        dut,
        "block_read_5",
        [(ADDR << 1) | 0, 0x52, (ADDR << 1) | 1],
        [5] + [0xB0 + i for i in range(5)],
        block_read=True,
    )


@cocotb.test()
async def test_smbus_block_read_32(dut):
    """Maximum-length 32-byte Block Read, including final master NACK and STOP."""
    start_clock(dut)
    payload = [32] + [(0xC0 + i) & 0xFF for i in range(32)]
    await _run_wr_sr_rd_case(
        dut,
        "block_read_32",
        [(ADDR << 1) | 0, 0x53, (ADDR << 1) | 1],
        payload,
        block_read=True,
    )


@cocotb.test()
async def test_smbus_process_call_pec(dut):
    """Process Call + PEC: A0 40 11 22 A1 33 44 -> PEC D1."""
    start_clock(dut)
    pec = crc8_pec([0xA0, 0x40, 0x11, 0x22, 0xA1, 0x33, 0x44])
    assert pec == 0xD1
    data, resp = await _run_wr_sr_rd_case(
        dut,
        "process_call_pec",
        [0xA0, 0x40, 0x11, 0x22, 0xA1],
        [0x33, 0x44, pec],
    )
    assert data == [0x33, 0x44, 0xD1]
    assert resp.master_acks == ["ACK", "ACK", "NACK"]


@cocotb.test()
async def test_smbus_address_nack(dut):
    """Negative: bench NACKs address -> STOP, both pads released, NACK status."""
    start_clock(dut)
    resp, status_byte = await _run_write_case(
        dut,
        "nack_addr",
        [(ADDR << 1) | 0],
        responder_kw=dict(nack_addrs=(0,)),
    )
    assert status_byte == STATUS_NACK
    assert resp.saw_stop
    assert (int(dut.uio_oe.value) & 0x03) == 0


@cocotb.test()
async def test_smbus_data_nack(dut):
    """Negative: target NACKs a data byte; controller reports NACK and stops."""
    start_clock(dut)
    resp, status_byte = await _run_write_case(
        dut,
        "nack_data",
        [(ADDR << 1) | 0, 0x6D],
        responder_kw=dict(nack_data=True),
    )
    assert status_byte == STATUS_NACK
    assert resp.rx_bytes == [0x6D]
    assert resp.saw_stop
    assert (int(dut.uio_oe.value) & 0x03) == 0


@cocotb.test()
async def test_smbus_clock_stretch_and_timeout(dut):
    """Scaled clock-low timeout (TIMEOUT_SCALE=1000 -> 35 us): short passes, long aborts."""
    start_clock(dut)
    short_cycles = (SHORT_HOLD_NS * CLK_HZ) // 1_000_000_000  # 15 us = 900 clks
    long_cycles = (LONG_HOLD_NS * CLK_HZ) // 1_000_000_000    # 50 us = 3000 clks

    # Shorter than 35 us programmed limit -> completes cleanly.
    resp_ok, st_ok = await _run_write_case(
        dut,
        "stretch_short",
        [(ADDR << 1) | 0, 0x55],
        responder_kw=dict(stretch_at=(0, 8, False), stretch_cycles=short_cycles),
    )
    assert st_ok == STATUS_OK
    assert resp_ok.saw_stop

    # Longer than 35 us programmed limit -> idle pads, no second START, TIMEOUT status.
    resp_to, st_to = await _run_write_case(
        dut,
        "clock_low_timeout",
        [(ADDR << 1) | 0, 0x55],
        responder_kw=dict(stretch_at=(0, 8, False), stretch_cycles=long_cycles),
    )
    assert st_to == STATUS_TIMEOUT
    assert not resp_to.saw_stop
    assert (int(dut.uio_oe.value) & 0x03) == 0
