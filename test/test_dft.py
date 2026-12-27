"""DFT debug-scan suite (SPEC section 10).

Drives the DFT pins directly (ui_in[3]=CAPTURE, [4]=SHIFT_EN, [5]=SCAN_IN,
[6]=APPLY, [7]=STRAP; uo_out[1]=SCAN_OUT) on both the tapeout RTL and the
golden model in tb.v, decoding the shifted-out chain with the generated
bit map from scripts/gen_dft_chain.py.

The host SPI helper rewrites all of ui_in, so DFT pin sequences here are
driven manually with the host idle (CS_n high), except in latched-DFT
tests where the latched mode keeps DFT active across host transfers.
"""

import os
import sys

import cocotb
from cocotb.triggers import ClockCycles, RisingEdge, Timer

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "scripts"))
import gen_dft_chain  # noqa: E402

from bench_common import (  # noqa: E402
    JMP,
    SET,
    enable_lane,
    enc,
    load_lane,
    open_host,
    start_clock,
)

ROWS, SIZES = gen_dft_chain.layout()
W = SIZES["DFT_W"]
ROOT = os.path.join(os.path.dirname(__file__), "..")

# Cross-model compares mask the divider counters: tapeout counts down from
# DIV, golden counts up (SPEC section 10). Every other field must match.
DIV_CNT_MASK = 0
for _off, _w, _name, _m in ROWS:
    if _name.endswith(".div_cnt"):
        DIV_CNT_MASK |= ((1 << _w) - 1) << _off


def decode(chain):
    return {name: (chain >> off) & ((1 << w) - 1) for off, w, name, _m in ROWS}


def set_field(chain, name, value):
    for off, w, n, _m in ROWS:
        if n == name:
            mask = ((1 << w) - 1) << off
            return (chain & ~mask) | ((value & ((1 << w) - 1)) << off)
    raise KeyError(name)


# cocotb readback of a just-written ui_in returns the stale value until the
# coroutine yields, so DFT pin manipulation keeps a Python shadow instead
# of reading dut.ui_in.value back. Resync after host transfers (which
# rewrite ui_in wholesale) once a yield has flushed the writes.
_ui_shadow = {}


def _resync_ui(dut):
    _ui_shadow[id(dut)] = int(dut.ui_in.value)


def _set_bits(dut, mask, value):
    cur = _ui_shadow.get(id(dut), int(dut.ui_in.value))
    new = (cur & ~mask) | (value & mask)
    _ui_shadow[id(dut)] = new
    dut.ui_in.value = new


def _scan_out(dut, golden=False):
    src = dut.g_uo_out if golden else dut.uo_out
    return (int(src.value) >> 1) & 1


async def _clk_pulse(dut):
    await RisingEdge(dut.clk)
    await Timer(1, unit="ns")


async def reset_dft(dut, strap):
    dut.ena.value = 1
    dut.loopback.value = 0
    dut.od_mask.value = 0
    dut.uio_in.value = 0x02
    dut.ui_in.value = 0b100 | (strap << 7)
    _ui_shadow[id(dut)] = 0b100 | (strap << 7)
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 6)
    dut.rst_n.value = 1
    await ClockCycles(dut.clk, 3)  # strap latch sampled on the first edge


async def capture(dut):
    _set_bits(dut, 0x08, 0x08)
    await _clk_pulse(dut)
    _set_bits(dut, 0x08, 0)


async def shift_bit(dut, scan_in):
    _set_bits(dut, 0x30, 0x10 | (scan_in << 5))
    await _clk_pulse(dut)
    _set_bits(dut, 0x30, 0)


async def shift_out(dut, golden=False):
    """Shift the whole chain out, MSB (chain bit W-1) first."""
    value = 0
    for _ in range(W):
        value = (value << 1) | _scan_out(dut, golden)
        await shift_bit(dut, 0)
    return value


async def shift_in(dut, value):
    """Shift a full chain value in; result is bit-exact after W shifts."""
    for i in range(W):
        await shift_bit(dut, (value >> (W - 1 - i)) & 1)


async def apply_pulse(dut):
    _set_bits(dut, 0x40, 0x40)
    await _clk_pulse(dut)
    _set_bits(dut, 0x40, 0)


async def capture_chain(dut, golden=False):
    await capture(dut)
    return await shift_out(dut, golden)


@cocotb.test()
async def test_chain_map_matches_generator(dut):
    """Generated-compare gate: checked-in header/map == generator output."""
    with open(os.path.join(ROOT, "src", "dft_params.vh")) as fh:
        assert fh.read() == gen_dft_chain.build_params_vh()
    with open(os.path.join(ROOT, "docs", "dft_chain_map.md")) as fh:
        assert fh.read() == gen_dft_chain.build_map_md()


@cocotb.test()
async def test_reset_capture(dut):
    """Reset-state capture equals SPEC section 2 values, both models.

    The only 1 bits are the four DIV=1 fields and (tapeout only) the four
    div_cnt=1 fields, which pins the chain length and field positions.
    """
    start_clock(dut)
    await reset_dft(dut, strap=1)
    tape = decode(await capture_chain(dut))
    gold = decode(await capture_chain(dut, golden=True))
    for lane in range(4):
        assert tape["lane%d.div" % lane] == 1
        assert gold["lane%d.div" % lane] == 1
        assert tape["lane%d.div_cnt" % lane] == 1  # tapeout counts down, reset 1
        assert gold["lane%d.div_cnt" % lane] == 0  # golden counts up, reset 0
    for name, val in tape.items():
        if name.endswith(".div") or name.endswith(".div_cnt"):
            continue
        assert val == 0, "reset tapeout field %s = %d" % (name, val)
    for name, val in gold.items():
        if name.endswith(".div") or name.endswith(".div_cnt"):
            continue
        assert val == 0, "reset golden field %s = %d" % (name, val)


# SET P level=1; JMP to itself. P level and TX count are stable once the
# first instruction has ticked, so the capture is phase-independent.
SIMPLE_PROG = [enc(SET, a=0, b=1), enc(JMP, a=0, b=1)]


async def _run_simple_lane(dut):
    host = await open_host(dut)
    await load_lane(host, 0, SIMPLE_PROG, div=7, pinsel=0x10, pinmode=0)
    await host.push_tx(0, 0xA5)
    await host.push_tx(0, 0x5A)
    await host.write(0, 0x01, 1)
    await enable_lane(host, 0)
    await ClockCycles(dut.clk, 300)
    await host.end()
    _resync_ui(dut)
    return host


@cocotb.test()
async def test_capture_after_program_steps(dut):
    """Live freeze capture after known program steps, tapeout == golden."""
    start_clock(dut)
    await reset_dft(dut, strap=0)
    await _run_simple_lane(dut)
    _set_bits(dut, 0x80, 0x80)  # level strap: freeze without reset
    await ClockCycles(dut.clk, 2)
    tape_int = await capture_chain(dut)
    gold_int = await capture_chain(dut, golden=True)
    _set_bits(dut, 0x80, 0)
    assert tape_int & ~DIV_CNT_MASK == gold_int & ~DIV_CNT_MASK, (
        "tapeout/golden captures differ outside div_cnt: tape=%x gold=%x"
        % (tape_int & ~DIV_CNT_MASK, gold_int & ~DIV_CNT_MASK)
    )
    tape = decode(tape_int)
    assert tape["global.global_en"] == 1
    assert tape["lane0.lane_en"] == 1
    assert tape["lane0.div"] == 7
    assert tape["lane0.p_sel"] == 0
    assert tape["lane0.q_sel"] == 1
    assert tape["lane0.mapped"] == 1
    assert tape["lane0.tx_cnt"] == 2
    assert tape["lane0.tx_wptr"] == 2
    assert tape["lane0.p_lvl"] == 1


@cocotb.test()
async def test_apply_positive_latched_dft(dut):
    """Latched DFT: config writes work, executor writes ignored, apply forces."""
    start_clock(dut)
    await reset_dft(dut, strap=1)
    host = await open_host(dut)
    await host.write(0, 0x11, 123)  # DIV: config CSR, allowed in DFT
    await host.write(0, 0x12, 0x10)  # PINSEL P=0 Q=1
    await host.write(0, 0x14, 5)  # PC: executor state, ignored in DFT
    await host.end()
    _resync_ui(dut)

    base_int = await capture_chain(dut)
    base = decode(base_int)
    assert base["lane0.div"] == 123
    assert base["lane0.p_sel"] == 0
    assert base["lane0.q_sel"] == 1
    assert base["lane0.mapped"] == 1
    assert base["lane0.pc"] == 0

    modified = set_field(base_int, "lane0.pc", 9)
    modified = set_field(modified, "lane0.x", 0xA5)
    modified = set_field(modified, "lane0.p_lvl", 1)
    await shift_in(dut, modified)
    await apply_pulse(dut)

    after = decode(await capture_chain(dut))
    assert after["lane0.pc"] == 9
    assert after["lane0.x"] == 0xA5
    assert after["lane0.p_lvl"] == 1
    assert after["lane0.div"] == 123  # unmodified fields preserved

    host = await open_host(dut)
    assert await host.read(0, 0x14) == 9  # host-visible PC also forced
    await host.end()


@cocotb.test()
async def test_apply_refused_while_enabled(dut):
    """Apply gate: shifting garbage + APPLY while enabled changes nothing."""
    start_clock(dut)
    await reset_dft(dut, strap=0)
    await _run_simple_lane(dut)
    _set_bits(dut, 0x80, 0x80)
    await ClockCycles(dut.clk, 2)
    before_int = await capture_chain(dut)
    await shift_in(dut, (1 << W) - 1)
    await apply_pulse(dut)  # lane0 + global still enabled: refused
    after = decode(await capture_chain(dut))
    assert after == decode(before_int)
    assert after["lane0.div"] == 7
    assert after["global.global_en"] == 1
    _set_bits(dut, 0x80, 0)


@cocotb.test()
async def test_strap_off_pins_inert(dut):
    """Strap-off regression: DFT pins do nothing, uo[1] stays 0, state kept."""
    start_clock(dut)
    await reset_dft(dut, strap=0)
    host = await open_host(dut)
    await load_lane(host, 0, SIMPLE_PROG, div=11, pinsel=0x11, pinmode=0)
    await host.end()
    _resync_ui(dut)

    _set_bits(dut, 0x78, 0x78)  # CAPTURE|SHIFT_EN|SCAN_IN|APPLY, strap 0
    for _ in range(4):
        await _clk_pulse(dut)
        assert _scan_out(dut) == 0
        assert _scan_out(dut, golden=True) == 0
    _set_bits(dut, 0x78, 0)
    await ClockCycles(dut.clk, 2)

    _set_bits(dut, 0x80, 0x80)  # now freeze and prove config state intact
    await ClockCycles(dut.clk, 2)
    state = decode(await capture_chain(dut))
    _set_bits(dut, 0x80, 0)
    assert state["lane0.div"] == 11
    assert state["lane0.p_sel"] == 1
    assert state["lane0.q_sel"] == 1

    host = await open_host(dut)
    assert await host.read(0, 0x00) == 0x5031
    await host.end()
