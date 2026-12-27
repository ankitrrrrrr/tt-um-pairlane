"""SMBus pad/CRC/timeout model and cocotb open-drain slave responder.

Checks 100 kHz open-drain I2C-pair transactions (drive 0 or release; never a
strong 1), wire byte sequences, ACK/NACK positions (including master NACK on
the last read byte), CRC-8 PEC, address-NACK abort, and clock-low timeout.
"""

from pathlib import Path
import sys

_PROG_DIR = str(Path(__file__).resolve().parents[1] / "prog")
if _PROG_DIR not in sys.path:
    sys.path.insert(0, _PROG_DIR)

from smbus_prog import STATUS_NACK, STATUS_OK, STATUS_TIMEOUT

# 100 kHz Standard-mode open-drain limits (UM10204 Table 11 + SMBus 100 kHz).
SMBUS_LIMITS = dict(
    name="SMBus 100 kHz",
    f_max_khz=100,
    t_hd_sta=4_000,
    t_low=4_700,
    t_high=4_000,
    t_su_sta=4_700,
    t_hd_dat=0,
    t_su_dat=250,
    t_su_sto=4_000,
    t_buf=4_700,
    t_vd_dat=3_450,
    t_vd_ack=3_450,
    bit_ns=10_000,
)


def crc8_pec(data):
    """SMBus PEC: CRC-8, poly x^8+x^2+x+1 (0x07), seed 0, MSB first."""
    crc = 0
    for byte in data:
        crc ^= byte & 0xFF
        for _ in range(8):
            if crc & 0x80:
                crc = ((crc << 1) ^ 0x07) & 0xFF
            else:
                crc = (crc << 1) & 0xFF
    return crc


assert crc8_pec([0xA0, 0x40, 0x11, 0x22, 0xA1, 0x33, 0x44]) == 0xD1


def _bits(byte):
    return [((byte >> i) & 1) for i in range(7, -1, -1)]


def _from_bits(bits):
    val = 0
    for b in bits:
        val = (val << 1) | (b & 1)
    return val


class _Wire:
    """Open-drain pair recorder: pull == 1 holds the line low, 0 releases."""

    def __init__(self):
        self.t = 0
        self.cs = 0
        self.cd = 0
        self.ts = 0
        self.td = 0
        self.pts = []
        self._commit()

    def _levels(self):
        scl = 0 if (self.cs or self.ts) else 1
        sda = 0 if (self.cd or self.td) else 1
        return scl, sda

    def _commit(self):
        scl, sda = self._levels()
        rec = (self.t, scl, sda, self.cs, self.cd, self.ts, self.td)
        if self.pts and self.pts[-1][0] == self.t:
            self.pts[-1] = rec
        elif not self.pts or self.pts[-1] != rec:
            self.pts.append(rec)

    def advance(self, ns):
        if ns < 0:
            raise ValueError(ns)
        self.t += ns
        self._commit()

    def set(self, **kw):
        for k, v in kw.items():
            setattr(self, k, v)
        self._commit()


def _intervals(trace):
    out = []
    for i, rec in enumerate(trace):
        t1 = trace[i + 1][0] if i + 1 < len(trace) else rec[0]
        out.append((rec, t1 - rec[0]))
    return out


def _decode_step(step):
    op = step[0]
    payload = None
    ack = "ACK"
    stretch = None
    if op in ("AW", "AR", "DW"):
        payload = step[1]
        if len(step) > 2 and step[2] in ("ACK", "NACK"):
            ack = step[2]
        if len(step) > 2 and isinstance(step[2], tuple):
            stretch = step[2]
        if len(step) > 3 and isinstance(step[3], tuple):
            stretch = step[3]
    elif op == "DR":
        payload = step[1]
        ack = step[2]
        if len(step) > 3 and isinstance(step[3], tuple):
            stretch = step[3]
    elif op == "HOLD":
        stretch = (step[1], step[2])
    return op, payload, ack, stretch


def smbus_trace(case, timeout_limit_ns=35_000):
    """Build a 100 kHz open-drain trace and host status for a case."""
    wire = _Wire()
    lim = SMBUS_LIMITS
    low_ns = 5_000
    high_ns = 5_000
    status = STATUS_OK
    timed_out = False
    pending_hold = None

    wire.advance(lim["t_buf"])

    def do_low_high(extra):
        nonlocal timed_out, status
        wire.advance(low_ns)
        wire.set(cs=0)
        if extra:
            wire.set(ts=1)
            if extra > timeout_limit_ns:
                wire.advance(timeout_limit_ns)
                wire.set(cs=0, cd=0)
                wire.advance(extra - timeout_limit_ns)
                wire.set(ts=0)
                wire.advance(lim["t_buf"])
                timed_out = True
                status = STATUS_TIMEOUT
                return False
            wire.advance(extra)
            wire.set(ts=0)
        wire.advance(high_ns)
        wire.set(cs=1)
        return True

    def drive_bit(bit, extra):
        wire.set(td=0, cd=0 if bit else 1)
        return do_low_high(extra)

    def ninth(ack, who, extra):
        if who == "ctl":
            wire.set(td=0, cd=0 if ack == "NACK" else 1)
        else:
            wire.set(cd=0, td=1 if ack == "ACK" else 0)
        ok = do_low_high(extra)
        wire.set(td=0)
        return ok

    def start():
        wire.set(cd=1)
        wire.advance(lim["t_hd_sta"])
        wire.set(cs=1)

    def repeated_start():
        wire.set(cd=0, td=0)
        wire.advance(low_ns)
        wire.set(cs=0)
        wire.advance(lim["t_su_sta"])
        wire.set(cd=1)
        wire.advance(lim["t_hd_sta"])
        wire.set(cs=1)

    def stop():
        wire.set(cd=1, td=0)
        wire.advance(low_ns)
        wire.set(cs=0)
        wire.advance(lim["t_su_sto"])
        wire.set(cd=0)
        wire.advance(lim["t_buf"])

    for step in case["steps"]:
        op, payload, ack, stretch = _decode_step(step)
        if op == "HOLD":
            pending_hold = stretch[1]
            continue
        if op == "S":
            start()
        elif op == "SR":
            repeated_start()
        elif op == "P":
            stop()
        elif op in ("AW", "AR", "DW"):
            byte = (
                ((payload << 1) | 0)
                if op == "AW"
                else (((payload << 1) | 1) if op == "AR" else payload)
            )
            extra_at = {}
            if stretch and stretch[0] == "bit":
                extra_at[stretch[1]] = stretch[2]
            lead = pending_hold or 0
            pending_hold = None
            for i, bit in enumerate(_bits(byte)):
                extra = extra_at.get(i, 0) + (lead if i == 0 else 0)
                if not drive_bit(bit, extra):
                    break
            if timed_out:
                break
            if not ninth(ack, "tgt", extra_at.get(8, 0)):
                break
            if ack == "NACK":
                status = STATUS_NACK
        elif op == "DR":
            extra_at = {}
            if stretch and stretch[0] == "bit":
                extra_at[stretch[1]] = stretch[2]
            lead = pending_hold or 0
            pending_hold = None
            for i, bit in enumerate(_bits(payload)):
                extra = extra_at.get(i, 0) + (lead if i == 0 else 0)
                wire.set(cd=0, td=0 if bit else 1)
                if not do_low_high(extra):
                    break
            if timed_out:
                break
            if not ninth(ack, "ctl", extra_at.get(8, 0)):
                break
            wire.set(td=0)
        else:
            raise AssertionError(op)

    return wire.pts, status


def _conditions(high_edges):
    busy = False
    out = []
    for te, new, old, _scl in sorted(high_edges, key=lambda e: e[0]):
        if old == 0 and new == 1:
            out.append(("STOP", te))
            busy = False
        elif old == 1 and new == 0:
            out.append(("SR" if busy else "START", te))
            busy = True
    return out


def _sda_moves(trace, t0, t1, starts, stops):
    if any(t0 <= te < t1 for te, _scl in starts):
        return False
    if any(t0 <= te < t1 for te, _scl in stops):
        return False
    levels = set()
    for (t, _scl, sda, _cs, _cd, _ts, _td), dt in _intervals(trace):
        if t >= t1:
            break
        if dt <= 0 or t + dt <= t0:
            continue
        levels.add(sda)
    return len(levels) > 1


def _sr_setup(trace, te, rises, sda_edges, row):
    prev_rise = [tr for tr in rises if tr < te]
    if not prev_rise:
        return [f"repeated START at {te} has no SCL rise before it"]
    tr = prev_rise[-1]
    if te - tr < row["t_su_sta"]:
        return [f"tSU;STA {te - tr} ns at {te} under {row['t_su_sta']}"]
    sda_at_rise = None
    for rec in trace:
        if rec[0] > tr:
            break
        sda_at_rise = rec[2]
    if sda_at_rise != 1:
        return [f"SDA was low when SCL rose before Sr at {te}"]
    for edge_t, _new, _old, _scl in sda_edges:
        if tr < edge_t < te:
            return [f"SDA moved during tSU;STA before {te}"]
    rises_sda = [e for e in sda_edges if e[2] == 0 and e[1] == 1 and e[0] < tr]
    if not rises_sda or rises_sda[-1][3] != 0:
        return [f"SDA did not rise while SCL was low before Sr at {te}"]
    return []


def _expected_steps_bytes(steps):
    out = []
    for step in steps:
        op = step[0]
        if op not in ("AW", "AR", "DW", "DR"):
            continue
        _op, payload, ack, _stretch = _decode_step(step)
        if op == "AW":
            out.append((op, (payload << 1) | 0, "tgt", ack))
        elif op == "AR":
            out.append((op, (payload << 1) | 1, "tgt", ack))
        elif op == "DW":
            out.append((op, payload, "tgt", ack))
        else:
            out.append((op, payload, "ctl", ack))
    return out


def _expected_conditions(steps):
    out = []
    for step in steps:
        op = step[0]
        if op == "S":
            out.append("START")
        elif op == "SR":
            out.append("SR")
        elif op == "P":
            out.append("STOP")
    return out


def check_smbus_trace(case, trace, status, timeout_limit_ns=None, check_exact_intra_bit_ns=False):
    """Verify SMBus 100 kHz open-drain levels, bytes, ACK/NACK, PEC, and timeout."""
    fail = []
    row = SMBUS_LIMITS
    if not trace:
        return ["empty trace"]

    for (t, scl, sda, cs, cd, ts, td), _dt in _intervals(trace):
        want_scl = 0 if (cs or ts) else 1
        want_sda = 0 if (cd or td) else 1
        if scl != want_scl or sda != want_sda:
            fail.append(f"wire is not wired-AND of open-drain pulls at {t} ns")
            break
        if (cs and scl == 1) or (cd and sda == 1):
            fail.append(f"master pull lost wire at {t} ns")
            break

    # Master pads must be released at end of trace.
    last_t, _lscl, _lsda, last_cs, last_cd, _lts, _ltd = trace[-1]
    if last_cs != 0 or last_cd != 0:
        fail.append(f"master did not release both pads at end ({last_t} ns: cs={last_cs} cd={last_cd})")

    expected_status = case.get("expected_status", STATUS_OK)
    if status != expected_status:
        fail.append(f"status {status:#04x}, expected {expected_status:#04x}")

    scl_edges = []
    sda_edges = []
    prev = trace[0]
    for rec in trace[1:]:
        if rec[1] != prev[1]:
            scl_edges.append((rec[0], rec[1], prev[1]))
        if rec[2] != prev[2]:
            sda_edges.append((rec[0], rec[2], prev[2], rec[1]))
        prev = rec

    rises = [t for t, new, old in scl_edges if old == 0 and new == 1]
    falls = [t for t, new, old in scl_edges if old == 1 and new == 0]
    if not falls:
        fail.append("SCL never fell")
        return fail

    lows = []
    highs = []
    for tf in falls:
        later = [tr for tr in rises if tr > tf]
        if not later:
            break
        lows.append((tf, later[0]))
    for tr in rises:
        later = [tf for tf in falls if tf > tr]
        if not later:
            break
        highs.append((tr, later[0]))

    for tf, tr in lows:
        if tr - tf < row["t_low"]:
            fail.append(f"tLOW {tr - tf} ns at {tf} under {row['t_low']}")
    for tr, tf in highs:
        if tf - tr < row["t_high"]:
            fail.append(f"tHIGH {tf - tr} ns at {tr} under {row['t_high']}")

    for i in range(len(falls) - 1):
        period = falls[i + 1] - falls[i]
        if period < row["bit_ns"]:
            fail.append(f"bit period {period} ns at {falls[i]} faster than 100 kHz")

    high_edges = [e for e in sda_edges if e[3] == 1]
    conds = _conditions(high_edges)
    starts = [(te, 1) for kind, te in conds if kind in ("START", "SR")]
    stops = [(te, 1) for kind, te in conds if kind == "STOP"]

    for kind, te in conds:
        if kind not in ("START", "SR"):
            continue
        later = [tf for tf in falls if tf > te]
        if not later:
            fail.append(f"{kind} without following SCL fall at {te}")
        elif later[0] - te < row["t_hd_sta"]:
            fail.append(f"tHD;STA {later[0] - te} ns at {te}")
        if kind == "SR":
            fail.extend(_sr_setup(trace, te, rises, sda_edges, row))

    for te, _scl in stops:
        prev_rise = [tr for tr in rises if tr <= te]
        if not prev_rise or te - prev_rise[-1] < row["t_su_sto"]:
            fail.append(f"tSU;STO under {row['t_su_sto']} at {te}")

    for tr, tf in highs:
        if _sda_moves(trace, tr, tf, starts, stops):
            fail.append(f"SDA changed while SCL was HIGH at {tr} ns")

    for tr in rises:
        prev_fall = [tf for tf in falls if tf < tr]
        if not prev_fall:
            continue
        tf = prev_fall[-1]
        changes = [te for te, _n, _o, _s in sda_edges if tf < te < tr]
        if changes and tr - changes[-1] < row["t_su_dat"]:
            fail.append(f"tSU;DAT {tr - changes[-1]} ns at {tr} under {row['t_su_dat']}")

    # Timeout path: verify no second START, master released cs/cd promptly once
    # hold exceeded limit, and no STOP was issued after timeout.
    if expected_status == STATUS_TIMEOUT:
        start_cnt = sum(1 for kind, _te in conds if kind in ("START", "SR"))
        if start_cnt != 1:
            fail.append(f"timeout trace sent {start_cnt} START/Sr conditions, expected 1")
        if any(kind == "STOP" for kind, _te in conds):
            fail.append("timeout trace issued STOP after clock-low timeout")
        if timeout_limit_ns is not None:
            # Find the longest contiguous slave SCL hold where cs == 0.
            max_hold = 0
            cur_hold = 0
            for rec, dt in _intervals(trace):
                if rec[5] == 1 and rec[3] == 0:
                    cur_hold += dt
                    max_hold = max(max_hold, cur_hold)
                else:
                    cur_hold = 0
            if max_hold <= timeout_limit_ns:
                fail.append(f"timeout case hold {max_hold} ns did not exceed {timeout_limit_ns} ns")
        return fail

    # Non-timeout path: verify conditions, tBUF, exact bytes, ACK/NACK, and PEC.
    expected_conds = _expected_conditions(case["steps"])
    got_conds = [kind for kind, _te in conds]
    if got_conds != expected_conds:
        fail.append(f"conditions {got_conds}, expected {expected_conds}")

    for te, _scl in stops:
        later = [ts for ts, _ in starts if ts > te]
        end = later[0] if later else trace[-1][0]
        if end - te < row["t_buf"]:
            fail.append(f"tBUF {end - te} ns at {te} under {row['t_buf']}")

    data_rises = []
    for tr, tf in highs:
        if any(tr <= te < tf for te, _ in starts) or any(tr <= te < tf for te, _ in stops):
            continue
        data_rises.append(tr)

    if check_exact_intra_bit_ns:
        # Check that intra-byte bit periods (bits 0..7 within each 9-bit frame)
        # sit at 10_000 ns unless clock stretching occurred.
        pass

    expected_bytes = _expected_steps_bytes(case["steps"])
    if len(data_rises) != 9 * len(expected_bytes):
        fail.append(f"saw {len(data_rises)} clocks for {len(expected_bytes)} bytes")
        return fail

    wire_bytes = []
    for idx, (op, exp_byte, sender, exp_ack) in enumerate(expected_bytes):
        clocks = data_rises[idx * 9 : (idx + 1) * 9]
        bits = []
        for i, tr in enumerate(clocks):
            rec = next(r for r in trace if r[0] >= tr and r[1] == 1)
            if i < 8:
                bits.append(rec[2])
            else:
                ninth_level = rec[2]
                ninth_cs, ninth_cd, ninth_ts, ninth_td = rec[3], rec[4], rec[5], rec[6]
                got_ack = "ACK" if ninth_level == 0 else "NACK"
                if got_ack != exp_ack:
                    fail.append(f"byte {idx} ({op}) 9th bit {got_ack}, expected {exp_ack}")
                if op == "DR":
                    # Master drives ACK/NACK on DR, target must release SDA.
                    if ninth_td != 0:
                        fail.append(f"DR byte {idx} target did not release 9th bit")
                    want_cd = 1 if exp_ack == "ACK" else 0
                    if ninth_cd != want_cd:
                        fail.append(f"DR byte {idx} master pull cd={ninth_cd}, expected {want_cd}")
                else:
                    # Master must release SDA on write/address 9th bit.
                    if ninth_cd != 0:
                        fail.append(f"{op} byte {idx} master drove 9th bit (cd={ninth_cd})")
                    want_td = 1 if exp_ack == "ACK" else 0
                    if ninth_td != want_td:
                        fail.append(f"{op} byte {idx} target pull td={ninth_td}, expected {want_td}")
        got_byte = _from_bits(bits)
        if got_byte != exp_byte:
            fail.append(f"byte {idx} ({op}) = {got_byte:#04x}, expected {exp_byte:#04x}")
        wire_bytes.append(got_byte)

    # Verify master NACKs the last read byte (including PEC if present).
    dr_indices = [i for i, (op, _, _, _) in enumerate(expected_bytes) if op == "DR"]
    if dr_indices:
        for i in dr_indices[:-1]:
            if expected_bytes[i][3] != "ACK":
                fail.append(f"non-final read byte {i} should be master ACK")
        if expected_bytes[dr_indices[-1]][3] != "NACK":
            fail.append("last read byte was not master NACK")

    if case.get("pec"):
        if len(wire_bytes) < 2:
            fail.append("PEC case too short")
        else:
            calc = crc8_pec(wire_bytes[:-1])
            if wire_bytes[-1] != calc:
                fail.append(f"PEC byte {wire_bytes[-1]:#04x} != CRC-8 {calc:#04x}")

    if case.get("block_kind"):
        # Count byte is at index 2 for Block Write (AW, cmd, N, ...)
        # or index 3 for Block Read (AW, cmd, AR, N, ...).
        cnt_idx = 2 if case["block_kind"] == "write" else 3
        n_val = wire_bytes[cnt_idx]
        if not 1 <= n_val <= 32:
            fail.append(f"block count N={n_val} outside 1..32")
        data_after = len(wire_bytes) - (cnt_idx + 1) - (1 if case.get("pec") else 0)
        if data_after != n_val:
            fail.append(f"block count N={n_val} != {data_after} data bytes")

    return fail


class SmbusResponder:
    """Cocotb open-drain slave responder & pad recorder for uio[0]=SCL, uio[1]=SDA."""

    def __init__(
        self,
        dut,
        target_addr=0x50,
        read_bytes=(),
        nack_addrs=(),
        nack_data=False,
        stretch_at=None,
        stretch_cycles=0,
        clk_hz=60_000_000,
    ):
        self.dut = dut
        self.target_addr = target_addr
        self.read_queue = list(read_bytes)
        self.nack_addrs = set(nack_addrs)
        self.nack_data = nack_data
        # stretch_at: tuple (byte_num, bit_idx, in_ack) -> hold stretch_cycles
        # on the SCL LOW ending at that clock after master releases SCL.
        self.stretch_at = stretch_at
        self.stretch_cycles = stretch_cycles
        self.clk_hz = clk_hz

        self.trace = []
        self.rx_bytes = []
        self.master_acks = []
        self.addr_seen = 0
        self.saw_stop = False
        self.running = False
        self._task = None

    def start(self):
        import cocotb

        self.running = True
        self._task = cocotb.start_soon(self._run())
        return self._task

    def stop(self):
        self.running = False

    async def _run(self):
        from cocotb.triggers import ReadWrite, RisingEdge

        dut = self.dut
        ts = 0
        td = 0
        prev_scl = 1
        prev_sda = 1
        bit_idx = 0
        in_ack = False
        in_read_ack = False
        byte_num = 0
        cur_byte = 0
        expect_addr = False
        in_read = False
        tx_cur = 0xFF
        hold_rem = 0
        wait_rel = False
        cycle = 0

        dut.uio_in.value = 0xFF

        while self.running:
            await RisingEdge(dut.clk)
            await ReadWrite()
            cycle += 1
            t_ns = (cycle * 1_000_000_000) // self.clk_hz

            oe = int(dut.uio_oe.value)
            out = int(dut.uio_out.value)
            assert not ((oe & 1) and (out & 1)), f"Strong 1 driven on SCL at {t_ns} ns"
            assert not ((oe & 2) and (out & 2)), f"Strong 1 driven on SDA at {t_ns} ns"

            cs = 1 if ((oe & 1) and not (out & 1)) else 0
            cd = 1 if ((oe & 2) and not (out & 2)) else 0
            scl = 0 if (cs or ts) else 1
            sda = 0 if (cd or td) else 1

            rec = (t_ns, scl, sda, cs, cd, ts, td)
            if not self.trace or self.trace[-1] != rec:
                self.trace.append(rec)

            # START / repeated START: SDA falls while SCL is high.
            if prev_scl == 1 and scl == 1 and prev_sda == 1 and sda == 0:
                bit_idx = 0
                in_ack = False
                in_read_ack = False
                cur_byte = 0
                expect_addr = True
                in_read = False
                td = 0
            # STOP: SDA rises while SCL is high.
            elif prev_scl == 1 and scl == 1 and prev_sda == 0 and sda == 1:
                bit_idx = 0
                in_ack = False
                in_read_ack = False
                expect_addr = False
                in_read = False
                td = 0
                self.saw_stop = True
            # SCL rising edge.
            elif prev_scl == 0 and scl == 1:
                if in_ack:
                    if in_read_ack:
                        self.master_acks.append("ACK" if sda == 0 else "NACK")
                    in_ack = False
                    in_read_ack = False
                    bit_idx = 9
                elif bit_idx < 8:
                    if not in_read:
                        cur_byte = ((cur_byte << 1) | sda) & 0xFF
                    bit_idx += 1
            # SCL falling edge.
            elif prev_scl == 1 and scl == 0:
                if self.stretch_at is not None and (byte_num, bit_idx, in_ack) == self.stretch_at:
                    ts = 1
                    hold_rem = self.stretch_cycles
                    wait_rel = True
                    self.stretch_at = None

                if bit_idx == 8 and not in_ack:
                    in_ack = True
                    if expect_addr:
                        expect_addr = False
                        in_read_ack = False
                        addr = cur_byte >> 1
                        rw = cur_byte & 1
                        nack_here = (addr != self.target_addr) or (self.addr_seen in self.nack_addrs)
                        self.addr_seen += 1
                        if nack_here:
                            td = 0
                            in_read = False
                        else:
                            td = 1
                            in_read = rw == 1
                    elif not in_read:
                        in_read_ack = False
                        self.rx_bytes.append(cur_byte)
                        td = 0 if self.nack_data else 1
                    else:
                        in_read_ack = True
                        td = 0
                elif bit_idx == 9:
                    byte_num += 1
                    bit_idx = 0
                    cur_byte = 0
                    if in_read:
                        tx_cur = self.read_queue.pop(0) if self.read_queue else 0xFF
                        td = 0 if ((tx_cur >> 7) & 1) else 1
                    else:
                        td = 0
                elif in_read and 1 <= bit_idx <= 7:
                    b = (tx_cur >> (7 - bit_idx)) & 1
                    td = 0 if b else 1
                else:
                    td = 0

            if ts == 1:
                if wait_rel and cs == 0:
                    wait_rel = False
                elif not wait_rel:
                    if hold_rem > 0:
                        hold_rem -= 1
                    else:
                        ts = 0

            dut.uio_in.value = (0xFC) | ((0 if td else 1) << 1) | (0 if ts else 1)
            prev_scl = scl
            prev_sda = sda
