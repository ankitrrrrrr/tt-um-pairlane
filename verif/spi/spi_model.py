"""Pad checker, spec-trace model, and cocotb slave BFM for the SPI cases in spi_cases.py.

Follows the i2c_model.py / uart_model.py structure:
  - Pure-Python trace model (`spec_trace`), fault injector (`inject_fault`),
    and scoreboard (`check_trace`) runnable with zero simulator dependencies.
  - Cocotb live slave driver + pad recorder (`run_spi_frames`) feeding `check_trace`.

Never inspects RTL; scores strictly on the four external pads.
"""

from dataclasses import dataclass

from spi_prog import CLK_HZ, CS_PIN, MISO_PIN, MOSI_PIN, SCLK_PIN, half_period_clocks


@dataclass(frozen=True)
class PadSample:
    cycle: int
    cs: int
    sclk: int
    mosi: int
    miso: int
    cs_oe: int = 1
    sclk_oe: int = 1
    mosi_oe: int = 1
    miso_oe: int = 0


def mode_edges(mode):
    cpol = (mode >> 1) & 1
    cpha = mode & 1
    leading_to = 1 - cpol
    trailing_to = cpol
    if cpha == 0:
        sample_to = leading_to
        drive_to = trailing_to
    else:
        sample_to = trailing_to
        drive_to = leading_to
    return cpol, cpha, leading_to, trailing_to, sample_to, drive_to


def _byte_bits(val, msb_first=True):
    if msb_first:
        return [((val >> (7 - i)) & 1) for i in range(8)]
    return [((val >> i) & 1) for i in range(8)]


def _assemble_bits(bits, msb_first=True):
    val = 0
    if msb_first:
        for b in bits:
            val = (val << 1) | b
    else:
        for i, b in enumerate(bits):
            val |= (b & 1) << i
    return val


def spec_trace(case):
    """Generate an ideal clock-cycle trace from the SPI bench specification."""
    mode = case["mode"]
    cpol, cpha, leading_to, trailing_to, _sample_to, _drive_to = mode_edges(mode)
    half = half_period_clocks(case["div"])
    msb_first = case.get("msb_first", True)
    tx_bytes = case["mosi_frames"]
    rx_bytes = case["miso_frames"]

    trace = []
    cyc = 0

    def emit(n, cs, sclk, mosi, miso):
        nonlocal cyc
        for _ in range(n):
            trace.append(PadSample(cyc, cs, sclk, mosi, miso, 1, 1, 1, 0))
            cyc += 1

    # Idle before Frame A
    emit(half, 1, cpol, 0, 0)

    for tx_b, rx_b in zip(tx_bytes, rx_bytes):
        tx_bits = _byte_bits(tx_b, msb_first=msb_first)
        rx_bits = _byte_bits(rx_b, msb_first=msb_first)

        if cpha == 0:
            # CS falls; bit 7 presented before first clock edge
            emit(1, 0, cpol, 0, rx_bits[0])
            emit(half - 1, 0, cpol, tx_bits[0], rx_bits[0])
            for i in range(8):
                # Leading (sample) edge
                emit(half, 0, leading_to, tx_bits[i], rx_bits[i])
                # Trailing (drive) edge
                nxt_mosi = tx_bits[i + 1] if i < 7 else tx_bits[7]
                nxt_miso = rx_bits[i + 1] if i < 7 else 0
                emit(1, 0, trailing_to, tx_bits[i], nxt_miso)
                emit(half - 1, 0, trailing_to, nxt_mosi, nxt_miso)
        else:
            # CS falls while SCLK stays idle
            emit(half, 0, cpol, 0, 0)
            for i in range(8):
                # Leading (drive) edge
                emit(half, 0, leading_to, tx_bits[i], rx_bits[i])
                # Trailing (sample) edge
                emit(half, 0, trailing_to, tx_bits[i], rx_bits[i])

        # CS rises with SCLK idle
        emit(half, 1, cpol, tx_bits[-1], 0)

    return trace


def inject_fault(trace, fault):
    """Mutate a valid trace to produce an illegal trace for negative bench verification."""
    pts = [PadSample(**vars(s)) for s in trace]

    def first_frame_edges():
        sclk_edges = []
        cs_fall = None
        cs_rise = None
        for idx in range(1, len(pts)):
            if pts[idx - 1].cs == 1 and pts[idx].cs == 0 and cs_fall is None:
                cs_fall = idx
            if cs_fall is not None and pts[idx].sclk != pts[idx - 1].sclk:
                sclk_edges.append(idx)
            if cs_fall is not None and pts[idx - 1].cs == 0 and pts[idx].cs == 1:
                cs_rise = idx
                break
        return cs_fall, sclk_edges, cs_rise

    if fault == "mosi_change_on_sample":
        _, edges, _ = first_frame_edges()
        idx = edges[0]  # first sample edge in mode 0
        pts[idx] = PadSample(**{**vars(pts[idx]), "mosi": pts[idx].mosi ^ 1})
        return pts

    if fault == "mosi_late_setup":
        _, edges, _ = first_frame_edges()
        idx = edges[0] - 1  # toggle 1 clock before sample edge
        pts[idx] = PadSample(**{**vars(pts[idx]), "mosi": pts[idx].mosi ^ 1})
        return pts

    if fault == "sclk_edge_cs_high":
        pts[1] = PadSample(**{**vars(pts[1]), "sclk": pts[1].sclk ^ 1})
        return pts

    if fault == "sclk_not_idle_at_cs_rise":
        _, _, cs_rise = first_frame_edges()
        pts[cs_rise - 1] = PadSample(**{**vars(pts[cs_rise - 1]), "sclk": pts[cs_rise - 1].sclk ^ 1})
        return pts

    if fault == "half_period_mismatch":
        _, edges, _ = first_frame_edges()
        # Shift second SCLK edge early by 2 clocks
        e1 = edges[1]
        for k in (e1 - 2, e1 - 1):
            pts[k] = PadSample(**{**vars(pts[k]), "sclk": pts[e1].sclk})
        return pts

    if fault == "freq_out_of_range":
        # Stretch every sample by 10x -> 0.6 MHz (< 1 MHz)
        stretched = []
        cyc = 0
        for s in pts:
            for _ in range(10):
                stretched.append(PadSample(**{**vars(s), "cycle": cyc}))
                cyc += 1
        return stretched

    if fault == "miso_oe_driven":
        pts[2] = PadSample(**{**vars(pts[2]), "miso_oe": 1})
        return pts

    if fault == "missing_sample_edge":
        _, edges, cs_rise = first_frame_edges()
        for k in range(edges[-2], cs_rise):
            pts[k] = PadSample(**{**vars(pts[k]), "sclk": pts[edges[-3]].sclk})
        return pts

    if fault == "stuck_mosi":
        return [PadSample(**{**vars(s), "mosi": 0}) for s in pts]

    raise ValueError(f"Unknown fault: {fault}")


def check_trace(case, trace):
    """Score a 4-pad trace strictly against the SPI bench contract. Returns list of error strings."""
    errors = []
    if not trace:
        return ["empty trace"]

    mode = case["mode"]
    half_wait = half_period_clocks(case["div"])
    msb_first = case.get("msb_first", True)
    expected_mosi = list(case["mosi_frames"])
    cpol, cpha, _leading_to, _trailing_to, sample_to, drive_to = mode_edges(mode)

    armed = False
    in_frame = False
    bits = []
    half_durations = []
    last_sclk_edge_cycle = None
    last_drive_cycle = None
    mosi_unstable = False
    captured = []
    prev = None

    for cur in trace:
        if cur.miso_oe != 0:
            errors.append(
                f"cycle {cur.cycle}: DUT drove MISO uio_oe=1 "
                f"(cs_oe={cur.cs_oe}, mosi_oe={cur.mosi_oe}, miso_oe={cur.miso_oe}, sclk_oe={cur.sclk_oe})"
            )
            break

        if not armed:
            if cur.cs_oe == 1 and cur.cs == 1 and cur.sclk_oe == 1 and cur.sclk == cpol:
                armed = True
                prev = cur
            continue

        if cur.cs_oe != 1 or cur.sclk_oe != 1 or cur.mosi_oe != 1:
            errors.append(
                f"cycle {cur.cycle}: output enable dropped (cs={cur.cs_oe}, sclk={cur.sclk_oe}, mosi={cur.mosi_oe})"
            )
            break

        cs_fell = (prev.cs == 1 and cur.cs == 0)
        cs_rose = (prev.cs == 0 and cur.cs == 1)
        sclk_edge = (cur.sclk != prev.sclk)
        mosi_edge = (cur.mosi != prev.mosi)

        if not in_frame:
            if sclk_edge:
                errors.append(f"cycle {cur.cycle}: SCLK edge while CS high")
            if cur.sclk != cpol:
                errors.append(f"cycle {cur.cycle}: SCLK={cur.sclk} != CPOL={cpol} while CS high")
            if cs_fell:
                in_frame = True
                bits = []
                half_durations = []
                last_sclk_edge_cycle = None
                last_drive_cycle = cur.cycle
                mosi_unstable = False
        else:
            if cs_rose:
                if sclk_edge:
                    errors.append(f"cycle {cur.cycle}: SCLK changed on same cycle CS rose")
                if prev.sclk != cpol or cur.sclk != cpol:
                    errors.append(f"cycle {cur.cycle}: SCLK != CPOL={cpol} before CS rose")
                if len(bits) != 8:
                    errors.append(f"frame {len(captured)}: expected 8 sample edges, got {len(bits)}")
                if len(half_durations) != 15:
                    errors.append(
                        f"frame {len(captured)}: expected 15 half-periods, got {len(half_durations)}"
                    )
                for idx_h, dur in enumerate(half_durations):
                    if abs(dur - half_wait) > 1:
                        errors.append(
                            f"frame {len(captured)} half {idx_h}: width={dur} clks, expected {half_wait} +/- 1"
                        )
                if half_durations:
                    avg_period = (sum(half_durations) / len(half_durations)) * 2.0
                    freq_hz = CLK_HZ / avg_period
                    if not (1_000_000 <= freq_hz <= 10_000_000):
                        errors.append(
                            f"frame {len(captured)}: SCLK freq {freq_hz / 1e6:.2f} MHz out of [1, 10] MHz"
                        )
                if len(bits) == 8:
                    captured.append(_assemble_bits(bits, msb_first=msb_first))
                in_frame = False
            else:
                if sclk_edge:
                    if last_sclk_edge_cycle is not None:
                        half_durations.append(cur.cycle - last_sclk_edge_cycle)
                    last_sclk_edge_cycle = cur.cycle

                    if cur.sclk == sample_to:
                        if mosi_edge:
                            errors.append(
                                f"frame {len(captured)} bit {len(bits)} cycle {cur.cycle}: MOSI changed on sample edge"
                            )
                        if mosi_unstable:
                            errors.append(
                                f"frame {len(captured)} bit {len(bits)} cycle {cur.cycle}: MOSI unstable before sample edge"
                            )
                        bits.append(cur.mosi)

                    if cur.sclk == drive_to:
                        last_drive_cycle = cur.cycle
                        mosi_unstable = False

                if mosi_edge and not sclk_edge:
                    max_launch = max(1, (half_wait * 2) // 5)
                    if cur.cycle - last_drive_cycle > max_launch:
                        mosi_unstable = True

        prev = cur

    if not armed:
        errors.append("never armed (CS=1 and SCLK=CPOL with output enables driven)")
    if in_frame:
        errors.append("frame did not finish with CS rising")
    if captured != expected_mosi:
        errors.append(
            f"MOSI byte mismatch: expected {[hex(x) for x in expected_mosi]}, got {[hex(x) for x in captured]}"
        )
    return errors


# ---- Cocotb live slave BFM + pad recorder ----

def _bit_get(val, pin):
    return (val >> pin) & 1


def _set_miso(dut, bit):
    cur = int(dut.uio_in.value)
    if bit:
        cur |= (1 << MISO_PIN)
    else:
        cur &= ~(1 << MISO_PIN)
    dut.uio_in.value = cur


async def run_spi_frames(dut, case, timeout_clks=1500):
    """Run slave BFM on MISO while recording 4-pad trace, then score via check_trace."""
    from cocotb.triggers import ReadWrite, RisingEdge

    mode = case["mode"]
    msb_first = case.get("msb_first", True)
    slave_bytes = case["miso_frames"]
    cpol, cpha, _leading_to, _trailing_to, _sample_to, drive_to = mode_edges(mode)

    _set_miso(dut, 0)
    trace = []
    armed = False
    in_frame = False
    frames_done = 0
    slave_bit_idx = 0
    prev_cs = 1
    prev_sclk = cpol

    for cycle in range(timeout_clks):
        await RisingEdge(dut.clk)
        await ReadWrite()

        oe = int(dut.uio_oe.value)
        out = int(dut.uio_out.value)
        uin = int(dut.uio_in.value)

        cs_oe = _bit_get(oe, CS_PIN)
        sclk_oe = _bit_get(oe, SCLK_PIN)
        mosi_oe = _bit_get(oe, MOSI_PIN)
        miso_oe = _bit_get(oe, MISO_PIN)

        cs = _bit_get(out, CS_PIN) if cs_oe else 1
        sclk = _bit_get(out, SCLK_PIN) if sclk_oe else cpol
        mosi = _bit_get(out, MOSI_PIN) if mosi_oe else 0
        miso = _bit_get(uin, MISO_PIN)

        trace.append(PadSample(cycle, cs, sclk, mosi, miso, cs_oe, sclk_oe, mosi_oe, miso_oe))

        if not armed:
            if cs_oe == 1 and cs == 1 and sclk_oe == 1 and sclk == cpol:
                armed = True
                prev_cs = cs
                prev_sclk = sclk
            continue

        cs_fell = (prev_cs == 1 and cs == 0)
        cs_rose = (prev_cs == 0 and cs == 1)
        sclk_edge = (sclk != prev_sclk)

        if not in_frame and cs_fell and frames_done < len(slave_bytes):
            in_frame = True
            slave_bit_idx = 0
            bits = _byte_bits(slave_bytes[frames_done], msb_first=msb_first)
            if cpha == 0:
                _set_miso(dut, bits[0])
                slave_bit_idx = 1
            else:
                _set_miso(dut, 0)
        elif in_frame:
            if cs_rose:
                in_frame = False
                frames_done += 1
                _set_miso(dut, 0)
                if frames_done == len(slave_bytes):
                    break
            elif sclk_edge and sclk == drive_to:
                bits = _byte_bits(slave_bytes[frames_done], msb_first=msb_first)
                if slave_bit_idx < 8:
                    _set_miso(dut, bits[slave_bit_idx])
                    slave_bit_idx += 1
                else:
                    _set_miso(dut, 0)

        prev_cs = cs
        prev_sclk = sclk

    failures = check_trace(case, trace)
    assert not failures, f"{case['id']}: {failures}"
    return trace
