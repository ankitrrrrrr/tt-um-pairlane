"""Cross-lane concurrency: UART TX (lane 0) overlapping I2C master (lane 1).

SPEC section 8 plus-case: "UART on lane 0 and I2C on lane 1 at the same time".
Both lane programs are preloaded (with TX FIFO bytes) while the lanes are
disabled, then global enable + both lane enables are issued back-to-back so
the two waveforms run simultaneously:

- Lane 0: verif/uart tx_bytes_program at 115200 (DIV=BIT_115200), Q on uio[0].
  P is deliberately mapped to uio[1] rather than uart_prog.TX_PINSEL's P=2:
  uio[2] is lane 1's SDA, and SPEC section 4 pad arbitration ("the lower lane
  keeps the pad") would let lane 0's unused P steal SDA from lane 1.  The TX
  program uses Q only, so P's index is free to choose.  Frames are captured
  with verif/uart/models capture_tx_frame/check_frames on pad 0.
- Lane 1: verif/i2c i2c_write_nack_program (data-only write, <=4 TX bytes),
  open-drain, MSB-first (shift_dir=1), P=SDA=uio[2], Q=SCL=uio[3],
  PINMODE=0x03, DIV_FM.  i2c_prog.load_program is hard-coded to lane 0 /
  pads 0-1, so this file loads lane 1 with its own sequence.  TX FIFO is
  preloaded [addrW=0xA0 (0x50<<1|0), data] before enable; the program emits
  START, both bytes and STOP (aborting to STOP on a NACK).

The I2C target is a small inline cocotb coroutine (the verif/i2c bus model
in test_i2c.py is lane-0/pad-0-1 specific): it resolves SDA/SCL as the
wired-AND of the DUT open-drain pull and its own target pull, drives the
resolved levels onto uio_in[2:3] (tb.v od_mask=0x0C applies the same
wired-AND in-harness), ACKs (pulls SDA low) during the 9th clock of the
address byte and, per test, of the data byte, decodes both bytes + ACK
levels sampled on SCL rises, and timestamps START/STOP.  It also monitors
pad 0 for the UART start edge so overlap of the two transactions can be
asserted from timestamps.
"""

from pathlib import Path
import sys

_ROOT = Path(__file__).resolve().parents[1]
for _p in (
    _ROOT / "test",
    _ROOT / "verif" / "uart" / "models",
    _ROOT / "verif" / "uart" / "prog",
    _ROOT / "verif" / "i2c" / "models",
    _ROOT / "verif" / "i2c" / "prog",
):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

import cocotb
from cocotb.triggers import ReadWrite, RisingEdge
from cocotb.utils import get_sim_time

from bench_common import enable_lane, load_lane, open_host, reset, start_clock
from uart_model import capture_tx_frame, check_frames
from uart_prog import BIT_115200, tx_bytes_program
from i2c_prog import DIV_FM, i2c_write_nack_program

SDA_PIN = 2
SCL_PIN = 3
I2C_PINSEL_L1 = (SCL_PIN << 4) | SDA_PIN  # P=SDA=2, Q=SCL=3
I2C_PINMODE_OD = 0x03
# Lane 0: Q=TX on pad 0; P on pad 1 (unused, avoids stealing lane1 SDA pad 2).
UART_PINSEL_L0 = (0 << 4) | 1


async def load_i2c_lane1(host, program, div):
    """Lane-1 load mirroring i2c_prog.load_program but for lane 1 / pads 2,3."""
    await host.write(1, 0x10, 0)
    await host.write_imem(1, program)
    await host.write(1, 0x11, div)
    await host.write(1, 0x12, I2C_PINSEL_L1)
    await host.write(1, 0x13, I2C_PINMODE_OD)
    await host.write(1, 0x14, 0)
    await host.write(1, 0x10, (1 << 2))  # shift_dir=1 (MSB first), disabled


async def i2c_target(dut, state, ack_data=True, max_cycles=120000):
    """Inline I2C wired-AND target on pads 2/3 + UART pad-0 edge monitor."""
    td = 0  # target SDA pull (1 = holding low)
    prev_scl = 1
    prev_sda = 1
    in_byte = False
    bit_idx = -1
    bits = []
    byte_idx = 0
    uart_prev = 1
    state.update(bytes=[], starts=[], stops=[], violations=0,
                 uart_start_ps=None, timeout=False)

    def drive(sda, scl):
        cur = int(dut.uio_in.value)
        dut.uio_in.value = (
            (cur & ~((1 << SDA_PIN) | (1 << SCL_PIN)))
            | (sda << SDA_PIN)
            | (scl << SCL_PIN)
        )

    for _cyc in range(max_cycles):
        await RisingEdge(dut.clk)
        await ReadWrite()
        oe = int(dut.uio_oe.value)
        out = int(dut.uio_out.value)
        t_ps = int(get_sim_time("ps"))

        # SPEC 7 open-drain: the DUT must never drive a strong 1 on I2C pads.
        for pin in (SDA_PIN, SCL_PIN):
            if ((oe >> pin) & 1) and ((out >> pin) & 1):
                state["violations"] += 1

        cd = 1 if (((oe >> SDA_PIN) & 1) and (((out >> SDA_PIN) & 1) == 0)) else 0
        cs = 1 if (((oe >> SCL_PIN) & 1) and (((out >> SCL_PIN) & 1) == 0)) else 0
        scl = 0 if cs else 1
        sda = 0 if (cd or td) else 1
        drive(sda, scl)

        # UART pad-0 start-edge monitor (same rule as capture_tx_frame).
        oe0 = (oe >> 0) & 1
        bit0 = (out >> 0) & 1
        if state["uart_start_ps"] is None and uart_prev == 1 and bit0 == 0 and oe0 == 1:
            state["uart_start_ps"] = t_ps
        uart_prev = bit0 if oe0 else 1

        # START / STOP on the resolved bus.
        if prev_scl == 1 and scl == 1 and prev_sda == 1 and sda == 0:
            state["starts"].append(t_ps)
            in_byte = True
            bit_idx = -1
            bits = []
            td = 0
        elif prev_scl == 1 and scl == 1 and prev_sda == 0 and sda == 1:
            state["stops"].append(t_ps)
            break

        # SCL fall: advance the bit; pull SDA low for the 9th-clock ACK.
        if prev_scl == 1 and scl == 0 and in_byte:
            bit_idx += 1
            if bit_idx >= 9:
                bit_idx = 0
                bits = []
            if bit_idx == 8:
                ack = True if byte_idx == 0 else ack_data
                td = 1 if ack else 0
            elif bit_idx == 0:
                td = 0
            sda = 0 if (cd or td) else 1
            drive(sda, scl)

        # SCL rise: sample SDA; finalize the byte on the 9th sample.
        if prev_scl == 0 and scl == 1 and in_byte and bit_idx >= 0:
            bits.append(sda)
            if bit_idx == 8 and len(bits) >= 9:
                byte = 0
                for b in bits[:8]:
                    byte = (byte << 1) | b
                state["bytes"].append((byte, bits[8]))
                byte_idx = len(state["bytes"])

        prev_scl, prev_sda = scl, sda
    else:
        state["timeout"] = True


async def run_overlap(dut, uart_byte, data_byte, ack_data, expected_bytes):
    start_clock(dut)
    await reset(dut, od_mask=(1 << SDA_PIN) | (1 << SCL_PIN), uio_in=0x0C)
    host = await open_host(dut)

    # Loads and TX preloads complete while both lanes are disabled.
    await load_lane(host, 0, tx_bytes_program(), BIT_115200, UART_PINSEL_L0)
    await load_i2c_lane1(host, i2c_write_nack_program(), DIV_FM)
    await host.push_tx(0, uart_byte)
    await host.push_tx(1, (0x50 << 1) | 0)  # addrW 0xA0
    await host.push_tx(1, data_byte)

    state = {}
    target_task = cocotb.start_soon(i2c_target(dut, state, ack_data=ack_data))
    cap_task = cocotb.start_soon(
        capture_tx_frame(dut, BIT_115200, nbytes=1, timeout_bits=40)
    )

    # Global enable, then both lane enables back-to-back: the transactions
    # overlap in time from here.
    await host.write(0, 0x01, 1)
    await enable_lane(host, 0)
    await enable_lane(host, 1, flags=(1 << 2))  # keep shift_dir=1
    await host.end()

    samples = await cap_task
    uart_end_ps = int(get_sim_time("ps"))
    check_frames(samples, BIT_115200, [uart_byte])

    await target_task
    assert not state["timeout"], f"I2C target timeout, partial state: {state}"
    assert state["violations"] == 0, f"DUT drove strong 1 on I2C pad: {state}"
    assert state["bytes"] == expected_bytes, (
        f"I2C decoded {[(hex(b), a) for b, a in state['bytes']]}, "
        f"expected {[(hex(b), a) for b, a in expected_bytes]}"
    )
    assert len(state["starts"]) == 1 and len(state["stops"]) == 1, state

    # Overlap: the I2C [START, STOP] interval intersects the UART frame
    # interval [start edge, capture completion].
    i2c_start, i2c_stop = state["starts"][0], state["stops"][0]
    assert state["uart_start_ps"] is not None, "UART start edge on pad0 not seen"
    assert i2c_start < uart_end_ps and state["uart_start_ps"] < i2c_stop, (
        f"transactions did not overlap: uart_start={state['uart_start_ps']}ps "
        f"uart_end={uart_end_ps}ps i2c_start={i2c_start}ps i2c_stop={i2c_stop}ps"
    )


@cocotb.test()
async def test_uart_i2c_overlap_ack(dut):
    """UART 0x5A on lane0 overlaps ACKed I2C write (0x50, 0xA5) on lane1."""
    await run_overlap(dut, 0x5A, 0xA5, True, [(0xA0, 0), (0xA5, 0)])


@cocotb.test()
async def test_uart_i2c_overlap_data_nack(dut):
    """UART 0x96 still completes while lane1 I2C aborts to STOP on data NACK."""
    await run_overlap(dut, 0x96, 0x3C, False, [(0xA0, 0), (0x3C, 1)])
