"""Pad checker for the UM10204 cases in i2c_cases.py.

A trace is the resolved wire plus each side's open-drain pull (1 = holding
the line low). Ultra Fast-mode is push-pull: the controller drives 0 and 1,
and the target pull stays 0. The checker never looks at RTL.
"""

import math


def _bits(byte):
    return [((byte >> i) & 1) for i in range(7, -1, -1)]


def _period_ns(limits):
    return math.ceil(1_000_000_000 / (limits["f_max_khz"] * 1_000))


def _low_used(limits):
    """Controller LOW that keeps one bit at or under fSCL max with zero rise/fall.

    Table mins of tLOW + tHIGH are shorter than 1/fSCL. Section 6 counts rise
    and fall inside the bit. A zero-delay bench has to spend that budget in
    the LOW instead. Hs-mode at 100 pF uses the §6.2 200 ns / 100 ns example.
    """
    if limits.get("example_low"):
        return limits["example_low"]
    extra = _period_ns(limits) - limits["t_low"] - limits["t_high"]
    if extra < 0:
        extra = 0
    return limits["t_low"] + extra


def _high_used(limits):
    if limits.get("example_high"):
        return limits["example_high"]
    return limits["t_high"]


class _Wire:
    """Open-drain pulls are 1 = holding the line low. Push-pull stores the level."""

    def __init__(self, push_pull):
        self.push = push_pull
        self.t = 0
        self.cs = 1 if push_pull else 0
        self.cd = 1 if push_pull else 0
        self.ts = 0
        self.td = 0
        # The loaded program is the controller. ROLE is not a pin mux.
        self.owner = "A"
        self.pts = []
        self._commit()

    def _levels(self):
        if self.push:
            return self.cs, self.cd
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
        if ns == 0:
            self._commit()
            return
        self.t += ns
        self._commit()

    def set(self, **kw):
        for name, value in kw.items():
            setattr(self, name, value)
        self._commit()

    def _ctl(self, scl, value):
        if self.owner == "A":
            self.set(cs=value) if scl else self.set(cd=value)
        else:
            self.set(ts=value) if scl else self.set(td=value)

    def _tgt(self, scl, value):
        if self.owner == "A":
            self.set(ts=value) if scl else self.set(td=value)
        else:
            self.set(cs=value) if scl else self.set(cd=value)

    def scl_low(self):
        self._ctl(True, 0 if self.push else 1)

    def scl_release(self):
        # Open-drain release. Push-pull drives a strong 1, which Table 15 requires.
        self._ctl(True, 1 if self.push else 0)

    def sda_bit(self, bit):
        """Controller drives this SDA bit and the target lets go."""
        self._tgt(False, 0)
        if self.push:
            self._ctl(False, bit)
        else:
            self._ctl(False, 0 if bit else 1)

    def target_bit(self, bit):
        """Target drives this SDA bit. Controller has released SDA."""
        self._ctl(False, 0)
        self._tgt(False, 0 if bit else 1)

    def target_scl(self, pull):
        self._tgt(True, pull)

    def release_target_sda(self):
        self._tgt(False, 0)


def _decode_step(step):
    """Normalize a case step to (op, payload, ack, stretch)."""
    op = step[0]
    payload = None
    ack = "ACK"
    stretch = None
    if op in ("AW", "DW", "CODE"):
        payload = step[1]
        if len(step) > 2 and step[2] in ("ACK", "NACK"):
            ack = step[2]
        if len(step) > 2 and isinstance(step[2], tuple):
            stretch = step[2]
        if len(step) > 3 and isinstance(step[3], tuple):
            stretch = step[3]
    elif op == "AR":
        payload = step[1]
    elif op == "DR":
        payload = step[1]
        ack = step[2]
    elif op == "HOLD":
        stretch = (step[1], step[2])
    return op, payload, ack, stretch


def spec_trace(case, limits):
    """One waveform that sits on the spec floors for this case.

    Illegal cases still produce a trace so the checker can reject them.
    """
    mode = case["mode"]
    hs = mode.startswith("HS")
    # Controller code is Fast-mode until repeated START. §5.3.2.
    phase = "FS" if hs else mode
    wire = _Wire(limits["UFM"]["push_pull"] if mode == "UFM" else False)
    pending = None  # (kind, ns) applied to the next low the controller releases

    def lim():
        if phase == "HS":
            return limits[mode]
        if phase == "FS":
            return limits["FM"]
        return limits[mode]

    def hold_low(extra):
        """Stay low for the mode's LOW, then let a target extend it."""
        row = lim()
        low = _low_used(row)
        # Data is already on SDA. Setup is this whole LOW, past tSU;DAT.
        need = case.get("setup_on_stretch_ns", 0) if extra else 0
        if need and low < need:
            low = need
        wire.advance(low)
        wire.scl_release()
        if extra:
            # A target holding the clock. Legal on an open-drain bus.
            # On UFm this is a second driver, which Table 7 rules out.
            wire.target_scl(1)
            wire.advance(extra)
            wire.target_scl(0)
        wire.advance(_high_used(row))
        wire.scl_low()
        wire.advance(1)

    def drive_bit(bit, extra):
        wire.sda_bit(bit)
        hold_low(extra)

    def ninth(ack, who, extra):
        # who == "ctl": the controller drives the 9th bit.
        # who == "tgt": the controller releases and the target answers.
        # UFm drives the 9th bit HIGH and ignores ACK. Table 7.
        if wire.push or who == "ctl":
            bit = 1 if (wire.push or ack == "NACK") else 0
            wire.sda_bit(bit)
        else:
            wire.target_bit(0 if ack == "ACK" else 1)
        hold_low(extra)
        wire.release_target_sda()

    def byte_out(byte, ack, who, stretch):
        extra_at = {}
        if stretch and stretch[0] == "bit":
            extra_at[stretch[1]] = stretch[2]
        lead = 0
        nonlocal pending
        if pending:
            lead = pending[1]
            pending = None
        for i, bit in enumerate(_bits(byte)):
            extra = extra_at.get(i, 0) + (lead if i == 0 else 0)
            drive_bit(bit, extra)
        ninth(ack, who, extra_at.get(8, 0))

    def start():
        row = lim()
        wire.sda_bit(0)
        wire.advance(row["t_hd_sta"])
        wire.scl_low()
        wire.advance(1)

    def stop():
        row = lim()
        wire.sda_bit(0)
        wire.advance(_low_used(row))
        wire.scl_release()
        wire.advance(row["t_su_sto"])
        wire.sda_bit(1)
        # After an Hs STOP the free time is Fast-mode tBUF. §5.3.2.
        buf = row["t_buf"]
        if buf is None:
            buf = limits["FM"]["t_buf"]
        wire.advance(buf)

    def repeated_start(entry_ns):
        row = lim()
        wire.sda_bit(1)
        wire.advance(_low_used(row))
        if entry_ns and not wire.push:
            wire.scl_release()
            wire.target_scl(1)
            wire.advance(entry_ns)
            wire.target_scl(0)
        else:
            wire.scl_release()
        wire.advance(row["t_su_sta"])
        wire.sda_bit(0)
        wire.advance(row["t_hd_sta"])
        wire.scl_low()
        wire.advance(1)

    # Idle high long enough that the first START is from a free bus.
    idle = lim()
    wire.advance(idle["t_buf"] or limits["FM"]["t_buf"])

    for step in case["steps"]:
        op, payload, ack, stretch = _decode_step(step)
        if op == "FS":
            phase = "FS"
            continue
        if op == "HOLD":
            pending = stretch
            continue
        if op == "SWAP":
            raise AssertionError(
                "no master/slave config: slave I2C is outside the engine spec"
            )
        if op == "S":
            start()
        elif op == "P":
            stop()
            if hs and phase == "HS":
                phase = "FS"
        elif op == "SR":
            entry = 0
            if pending and pending[0] == "entry":
                entry = pending[1]
                pending = None
            repeated_start(entry)
            if hs:
                phase = "HS"
        elif op == "CODE":
            byte_out(payload, "NACK", "tgt", None)
        elif op == "AW":
            who = "ctl" if (limits[mode]["push_pull"]) else "tgt"
            level = "NACK" if limits[mode]["push_pull"] else ack
            byte_out((payload << 1) | 0, level, who, stretch)
        elif op == "AR":
            byte_out((payload << 1) | 1, "ACK", "tgt", None)
        elif op == "DW":
            who = "ctl" if limits[mode]["push_pull"] else "tgt"
            level = "NACK" if limits[mode]["push_pull"] else ack
            byte_out(payload, level, who, stretch)
        elif op == "DR":
            # Controller releases SDA for the eight bits. Target drives them.
            extra_at = {}
            lead = 0
            if pending:
                lead = pending[1]
                pending = None
            for i, bit in enumerate(_bits(payload)):
                extra = lead if i == 0 else 0
                wire.target_bit(bit)
                hold_low(extra)
            ninth(ack, "ctl", extra_at.get(8, 0))
            wire.set(td=0)
        else:
            raise AssertionError(op)
    return wire.pts


def _conditions(high_edges):
    """Order START, repeated START and STOP.

    Both START and repeated START are SDA falling while SCL is high. The
    repeated one is the fall that happens while the bus is still busy.
    SDA rising while SCL is high clears the bus, so the next fall is a
    new START. §3.1.4.
    """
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


def _sr_setup(trace, te, rises, sda_edges, row):
    """tSU;STA is the SCL-high time before the fall, with SDA already high.

    SDA must have risen while SCL was low. A rise while SCL is high is a
    STOP, and the following fall is not a repeated START.
    """
    prev_rise = [tr for tr in rises if tr < te]
    if not prev_rise:
        return ["repeated START at %d has no SCL rise before it" % te]
    tr = prev_rise[-1]
    if te - tr < row["t_su_sta"]:
        return ["tSU;STA %d ns at %d under %d" % (te - tr, te, row["t_su_sta"])]
    sda_at_rise = None
    for rec in trace:
        if rec[0] > tr:
            break
        sda_at_rise = rec[2]
    if sda_at_rise != 1:
        return ["SDA was low when SCL rose before the repeated START at %d" % te]
    for edge_t, _new, _old, _scl in sda_edges:
        if tr < edge_t < te:
            return ["SDA moved during tSU;STA before %d" % te]
    rises_sda = [e for e in sda_edges if e[2] == 0 and e[1] == 1 and e[0] < tr]
    if not rises_sda:
        return ["repeated START at %d with SDA never released" % te]
    if rises_sda[-1][3] != 0:
        return ["SDA rose while SCL was high before the fall at %d" % te]
    return []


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


def _drop_spikes(edges, filt):
    """Drop an out-and-back SDA pulse shorter than tSP while SCL stays high."""
    if not filt:
        return edges
    kept = []
    i = 0
    while i < len(edges):
        if i + 1 < len(edges):
            t0, new0, old0, scl0 = edges[i]
            t1, new1, _old1, scl1 = edges[i + 1]
            if scl0 == 1 and scl1 == 1 and new1 == old0 and (t1 - t0) < filt:
                i += 2
                continue
        kept.append(edges[i])
        i += 1
    return kept


def _sda_moves(trace, t0, t1, filt, starts, stops):
    """True when SDA is not a single level across an SCL high.

    A high that already contains START or STOP is reported by those checks.
    A pulse shorter than tSP is the input filter, Table 10 / Table 13 / Table 15.
    """
    if any(t0 <= te < t1 for te, _scl in starts):
        return False
    if any(t0 <= te < t1 for te, _scl in stops):
        return False
    segs = []
    for (t, _scl, sda, _cs, _cd, _ts, _td), dt in _intervals(trace):
        if t >= t1:
            break
        if dt <= 0 or t + dt <= t0:
            continue
        a, b = max(t, t0), min(t + dt, t1)
        if b <= a:
            continue
        if segs and segs[-1][2] == sda:
            segs[-1] = (segs[-1][0], b, sda)
        else:
            segs.append((a, b, sda))
    if filt:
        cleaned = []
        i = 0
        while i < len(segs):
            a, b, level = segs[i]
            short = (b - a) < filt
            if short and 0 < i < len(segs) - 1 and segs[i - 1][2] == segs[i + 1][2]:
                i += 1
                continue
            if cleaned and cleaned[-1][2] == level:
                cleaned[-1] = (cleaned[-1][0], b, level)
            else:
                cleaned.append((a, b, level))
            i += 1
        segs = cleaned
    return len({level for _a, _b, level in segs}) > 1


def _intervals(trace):
    out = []
    for i, rec in enumerate(trace):
        t1 = trace[i + 1][0] if i + 1 < len(trace) else rec[0]
        out.append((rec, t1 - rec[0]))
    return out


def check_trace(case, trace, limits):
    """Return a list of spec failures. Empty means the trace meets the case."""
    fail = []
    mode = case["mode"]
    row0 = limits[mode]
    push = row0["push_pull"]
    allowed = {
        "SM": {"bit", "byte"},
        "FM": {"bit", "byte"},
        "FMP": {"bit", "byte"},
        "HS100": {"byte", "entry"},
        "HS400": {"byte", "entry"},
        "UFM": set(),
    }[mode]

    for (t, scl, sda, cs, cd, ts, td), _dt in _intervals(trace):
        if push:
            if ts or td:
                fail.append("UFm target drove the bus at %d ns" % t)
            if scl not in (0, 1) or sda not in (0, 1):
                fail.append("UFm level not 0 or 1 at %d ns" % t)
        else:
            want_scl = 0 if (cs or ts) else 1
            want_sda = 0 if (cd or td) else 1
            if scl != want_scl or sda != want_sda:
                fail.append("wire is not the wired-AND of the pulls at %d ns" % t)
            if cs and scl == 1 or cd and sda == 1:
                fail.append("controller pull lost the wire at %d ns" % t)

    # Clock edges from the controller's point of view: resolved SCL.
    edges = []
    prev = trace[0]
    for rec in trace[1:]:
        if rec[1] != prev[1]:
            edges.append((rec[0], rec[1], prev[1]))  # time, new, old
        prev = rec
    rises = [t for t, new, old in edges if old == 0 and new == 1]
    falls = [t for t, new, old in edges if old == 1 and new == 0]

    # Pair each fall with the following rise (a LOW) and each rise with the
    # following fall (a HIGH). Idle before the first fall is not a HIGH period.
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

    # Phase: Hs timing applies after the repeated START that follows the code.
    # Detect Sr as an SDA fall during a HIGH that is not the first START.
    sda_edges = []
    prev = trace[0]
    for rec in trace[1:]:
        if rec[2] != prev[2]:
            sda_edges.append((rec[0], rec[2], prev[2], rec[1]))
        prev = rec

    def lim_at(t):
        if not mode.startswith("HS"):
            return row0
        # First SDA fall is the F/S START. The next SDA fall while SCL is high
        # is the repeated START into Hs-mode. STOP (SDA rise while SCL high)
        # returns to Fast-mode.
        filt_hs = row0["t_sp"] or 0
        clean = _drop_spikes(sda_edges, filt_hs)
        starts = [te for te, new, old, scl in clean if old == 1 and new == 0 and scl == 1]
        stops = [te for te, new, old, scl in clean if old == 0 and new == 1 and scl == 1]
        if len(starts) >= 2 and t >= starts[1]:
            later_stop = [ts for ts in stops if ts > starts[1]]
            # The STOP edge itself is still Hs-mode. Fast-mode starts after it.
            if later_stop and t > later_stop[0]:
                return limits["FM"]
            return limits[mode]
        return limits["FM"]

    for tf, tr in lows:
        row = lim_at(tf)
        width = tr - tf
        if width < row["t_low"]:
            fail.append("tLOW %d ns at %d is under %d" % (width, tf, row["t_low"]))
    for tr, tf in highs:
        row = lim_at(tr)
        width = tf - tr
        if width < row["t_high"]:
            fail.append("tHIGH %d ns at %d is under %d" % (width, tr, row["t_high"]))

    # Bit period is fall to next fall, and must be at or under fSCL only as a
    # maximum frequency: the period must be at least 1/fSCL.
    for i in range(len(falls) - 1):
        row = lim_at(falls[i])
        period = falls[i + 1] - falls[i]
        need = math.ceil(1_000_000_000 / (row["f_max_khz"] * 1_000))
        if period < need:
            fail.append("bit period %d ns at %d is faster than %d kHz" % (period, falls[i], row["f_max_khz"]))

    # START is SDA falling while SCL is high. STOP is SDA rising while SCL
    # is high. Every other SDA change belongs in a LOW. §3.1.3, §3.1.4.
    # A pulse shorter than tSP is not an edge. Standard-mode has no tSP.
    filt = row0["t_sp"] or 0
    high_edges = _drop_spikes([e for e in sda_edges if e[3] == 1], filt)
    # A fall while SCL is high is a repeated START only when the bus is still
    # busy. After a STOP the next fall is a new START. §3.1.4.
    conds = _conditions(high_edges)
    starts = [(te, 1) for kind, te in conds if kind in ("START", "SR")]
    stops = [(te, 1) for kind, te in conds if kind == "STOP"]
    for kind, te in conds:
        if kind not in ("START", "SR"):
            continue
        later = [tf for tf in falls if tf > te]
        if not later:
            fail.append("START without a following SCL fall at %d" % te)
        else:
            row = lim_at(te)
            if later[0] - te < row["t_hd_sta"]:
                fail.append("tHD;STA %d ns at %d" % (later[0] - te, te))
        if kind == "SR":
            fail.extend(_sr_setup(trace, te, rises, sda_edges, lim_at(te)))
    for te, _scl in stops:
        prev_rise = [tr for tr in rises if tr <= te]
        row = lim_at(te)
        if not prev_rise or te - prev_rise[-1] < row["t_su_sto"]:
            fail.append("tSU;STO at %d" % te)
    expected = _expected_conditions(case["steps"])
    got = [kind for kind, _te in conds]
    if got != expected:
        fail.append("conditions %s, case asked for %s" % (got, expected))

    for tr, tf in highs:
        if _sda_moves(trace, tr, tf, filt, starts, stops):
            fail.append("SDA changed while SCL was HIGH at %d ns" % tr)

    # Bus free: STOP to the next START, or STOP to the end of the trace.
    stop_times = [te for te, scl in stops if scl == 1]
    start_times = [te for te, scl in starts if scl == 1]
    for te in stop_times:
        row = lim_at(te)
        buf = row["t_buf"] if row["t_buf"] is not None else limits["FM"]["t_buf"]
        later = [ts for ts in start_times if ts > te]
        end = later[0] if later else trace[-1][0]
        if end - te < buf:
            fail.append("tBUF %d ns at %d under %d" % (end - te, te, buf))

    # Data setup: last SDA change before each SCL rise, while SCL was low.
    stretch_setup = case.get("setup_on_stretch_ns")
    for tr in rises:
        # Find SDA changes in the preceding low.
        prev_fall = [tf for tf in falls if tf < tr]
        if not prev_fall:
            continue
        tf = prev_fall[-1]
        changes = [te for te, _n, _o, _s in sda_edges if tf < te < tr]
        row = lim_at(tr)
        su = row["t_su_dat"]
        # Note [4] applies to the rise that ends a stretch.
        stretched = _stretch_ns(trace, tf, tr)
        if stretched and stretch_setup:
            su = max(su, stretch_setup)
        if changes and tr - changes[-1] < su:
            fail.append("tSU;DAT %d ns at %d under %d" % (tr - changes[-1], tr, su))
        # Note [3]: a stretch does not have to meet tVD;DAT. Unstretched
        # controller data must be valid within tVD;DAT of the SCL fall.
        # A low period far longer than tVD;DAT + tLOW is a stretched clock
        # (target stretch above, or the host pausing the lane to refill the
        # 4-byte TX FIFO mid-frame, SPEC section 2): the receiver still
        # samples at the rise, guarded by the tSU;DAT check above.
        master_stretched = (tr - tf) > (row["t_vd_dat"] + row["t_low"]) if "t_vd_dat" in row else False
        if not stretched and not master_stretched and "t_vd_dat" in row and changes:
            if changes[-1] - tf > row["t_vd_dat"]:
                fail.append("tVD;DAT at %d" % tf)

    # Ninth-bit level and read NACK live in the case steps. Sample SDA at
    # each SCL rise and group by nines between START and STOP/Sr.
    samples = []
    for tr, tf in highs:
        # The rise that creates a repeated START or a STOP is not a data clock.
        if any(tr <= te < tf for te, _scl in starts):
            continue
        if any(tr <= te < tf for te, _scl in stops):
            continue
        level = None
        for rec in trace:
            if rec[0] >= tr and rec[1] == 1:
                level = rec[2]
                break
        samples.append((tr, level))

    # Stretch classification.
    kinds = _stretch_kinds(trace, falls, rises, sda_edges)
    for kind, t0 in kinds:
        if kind not in allowed or not case["legal"]:
            fail.append("stretch %s at %d ns is not legal in %s" % (kind, t0, mode))
        elif case["stretch"] is None:
            fail.append("trace stretched (%s) but the case does not" % kind)
    if case["stretch"] and case["legal"]:
        if not any(kind == case["stretch"] for kind, _t in kinds):
            fail.append("case asked for %s stretch and the trace has none" % case["stretch"])

    if case.get("spike_ns"):
        # The reference trace has no spike. The catalog self-check injects one
        # and calls check_trace again. Nothing to do on a clean trace.
        pass

    if push:
        _check_ufm_ninth(case, samples, fail)

    fail.extend(_check_roles(case, trace, highs, starts, stops, push))
    return fail


def _planned_bytes(steps):
    """Who owns SCL, and who drives each byte, from the case steps. §3.1, §3.1.10."""
    owner = "A"
    out = []
    for step in steps:
        op = step[0]
        if op == "SWAP":
            raise AssertionError(
                "no master/slave config: slave I2C is outside the engine spec"
            )
        if op not in ("AW", "AR", "DW", "DR", "CODE"):
            continue
        _op, payload, ack, _stretch = _decode_step(step)
        if op == "AW":
            bits = _bits((payload << 1) | 0)
            sender, ninth = "ctl", ack
        elif op == "AR":
            bits = _bits((payload << 1) | 1)
            sender, ninth = "ctl", "ACK"
        elif op == "DW":
            bits = _bits(payload)
            sender, ninth = "ctl", ack
        elif op == "DR":
            bits = _bits(payload)
            sender, ninth = "tgt", ack
        else:
            bits = _bits(payload)
            sender, ninth = "ctl", "NACK"
        out.append((owner, sender, bits, ninth, op))
    return out


def _other(side):
    return "B" if side == "A" else "A"


def _sda(rec, side):
    return rec[4] if side == "A" else rec[6]


def _clock_owner(trace, t_fall, push):
    prev = trace[0]
    for rec in trace[1:]:
        if rec[0] == t_fall and prev[1] == 1 and rec[1] == 0:
            if push:
                if prev[3] == 1 and rec[3] == 0 and rec[5] == 0 and rec[6] == 0:
                    return "A"
                return "bad"
            a = prev[3] == 0 and rec[3] == 1
            b = prev[5] == 0 and rec[5] == 1
            if a and not b:
                return "A"
            if b and not a:
                return "B"
            if a and b:
                return "both"
            return "neither"
        prev = rec
    return None


def _at_rise(trace, tr):
    for rec in trace:
        if rec[0] >= tr and rec[1] == 1:
            return rec
    return None


UNSET, MASTER, SLAVE = 0, 1, 2


class LaneRoles:
    """Host view of SPEC.md `0x18` ROLE and `0x03` ROLEMAP.

    A write sticks only while the lane is disabled. The pads are not in this
    object: the spec says the pins follow the program either way.
    """

    def __init__(self):
        self.role = [UNSET, UNSET, UNSET, UNSET]
        self.enabled = [0, 0, 0, 0]

    def write(self, lane, value):
        if self.enabled[lane]:
            return
        self.role[lane] = value & 3

    def read(self, lane):
        return self.role[lane]

    def rolemap(self):
        word = 0
        for lane, role in enumerate(self.role):
            word |= (role & 3) << (2 * lane)
        return word

    def set_enable(self, lane, on):
        self.enabled[lane] = 1 if on else 0


def check_role_host(lane=0):
    """Host sequence for the lane that runs the I2C program.

    While disabled, `0x18` = 1. Readback is 1, and that lane's two bits in
    `0x03` are 2'b01. A later write of `0x18` while the lane is enabled
    leaves the value at 1. ROLE is a label. It does not choose the controller.
    """
    roles = LaneRoles()
    assert roles.enabled[lane] == 0
    roles.write(lane, 1)
    assert roles.read(lane) == 1
    assert ((roles.rolemap() >> (2 * lane)) & 3) == 0b01
    roles.set_enable(lane, 1)
    roles.write(lane, 2)
    assert roles.read(lane) == 1
    assert ((roles.rolemap() >> (2 * lane)) & 3) == 0b01
    return roles


def _check_roles(case, trace, highs, starts, stops, push):
    """The I2C program drives SCL. A read only moves SDA.

    `0x18` does not select who clocks the bus. Slave I2C is outside section 8,
    so this check never looks for SCL falling edges from the other pin.
    """
    fail = []
    data = []
    for tr, tf in highs:
        if any(tr <= te < tf for te, _scl in starts):
            continue
        if any(tr <= te < tf for te, _scl in stops):
            continue
        data.append(tr)
    planned = _planned_bytes(case["steps"])
    if len(data) != 9 * len(planned):
        if case["legal"]:
            fail.append("role check saw %d clocks for %d bytes" % (len(data), len(planned)))
        return fail
    for n, (owner, sender, bits, ninth, op) in enumerate(planned):
        clocks = data[n * 9:(n + 1) * 9]
        sender_side = owner if sender == "ctl" else _other(owner)
        for i, tr in enumerate(clocks):
            fall = None
            prev = trace[0]
            for rec in trace[1:]:
                if rec[0] >= tr:
                    break
                if prev[1] == 1 and rec[1] == 0:
                    fall = rec[0]
                prev = rec
            who = _clock_owner(trace, fall, push)
            if who != owner or owner != "A":
                fail.append(
                    "%s: SCL owned by %s. The I2C program is the controller; "
                    "ROLE does not move SCL" % (op, who)
                )
                return fail
            rec = _at_rise(trace, tr)
            if i < 8:
                bit = bits[i]
                if push:
                    if sender != "ctl" or owner != "A":
                        fail.append("UFm %s would make the target transmit or add a controller" % op)
                        return fail
                    if rec[4] != bit or rec[6] != 0:
                        fail.append("UFm data bit %d not driven by the controller" % i)
                        return fail
                else:
                    want = 0 if bit else 1
                    if _sda(rec, sender_side) != want or _sda(rec, _other(sender_side)) != 0:
                        fail.append(
                            "%s bit %d driven by %s, configured transmitter is %s"
                            % (op, i, "the other side", sender_side)
                        )
                        return fail
            else:
                if push:
                    if rec[4] != 1:
                        fail.append("UFm 9th bit not driven HIGH")
                        return fail
                else:
                    ctl_pull = _sda(rec, owner)
                    tgt_pull = _sda(rec, _other(owner))
                    if op == "DR":
                        # Controller ACKs or NACKs. Target has released SDA.
                        want_ctl = 0 if ninth == "NACK" else 1
                        if ctl_pull != want_ctl or tgt_pull != 0:
                            fail.append("%s 9th bit, controller pull %s target pull %s" % (op, ctl_pull, tgt_pull))
                            return fail
                    elif ninth == "NACK":
                        if ctl_pull != 0 or tgt_pull != 0:
                            fail.append("%s NACK still driven" % op)
                            return fail
                    else:
                        # Target ACKs a write or an address. Controller released SDA.
                        if tgt_pull != 1 or ctl_pull != 0:
                            fail.append("%s ACK driven by the controller" % op)
                            return fail
    return fail


def _stretch_ns(trace, t_fall, t_rise):
    """How long the target alone held SCL low in this LOW period.

    The controller's own LOW is not a stretch. The program is that controller.
    """
    owner = _clock_owner(trace, t_fall, push=False)
    if owner not in ("A", "B"):
        return 0
    ctl = 3 if owner == "A" else 5
    tgt = 5 if owner == "A" else 3
    total = 0
    for rec, dt in _intervals(trace):
        t = rec[0]
        if t >= t_rise:
            break
        if t + dt <= t_fall:
            continue
        if rec[tgt] and not rec[ctl] and rec[1] == 0:
            a = max(t, t_fall)
            b = min(t + dt, t_rise)
            total += max(0, b - a)
    return total


def _stretch_kinds(trace, falls, rises, sda_edges):
    """Classify each target-only SCL hold as bit, byte, or entry."""
    found = []
    start_times = [te for te, new, old, scl in sda_edges if old == 1 and new == 0 and scl == 1]
    for i, tf in enumerate(falls):
        later = [tr for tr in rises if tr > tf]
        if not later:
            continue
        tr = later[0]
        if _stretch_ns(trace, tf, tr) <= 0:
            continue
        # What is this LOW? Count completed highs since the latest START
        # before tf. The next rise is clock number (n+1).
        prev_start = [ts for ts in start_times if ts < tf]
        origin = prev_start[-1] if prev_start else 0
        n_before = len([tr0 for tr0, tf0 in [(r, f) for r in rises for f in falls if False]])
        highs_since = [tr0 for tr0 in rises if origin < tr0 < tr]
        clock = len(highs_since) + 1  # this rise's index within the segment
        # Following high: if SDA falls during it, this LOW is the entry gap
        # before a repeated START.
        sda_fall_on_high = [
            te
            for te, new, old, scl in sda_edges
            if old == 1 and new == 0 and tr <= te
        ]
        next_fall = [tf2 for tf2 in falls if tf2 > tr]
        end_high = next_fall[0] if next_fall else trace[-1][0]
        entry = any(tr <= te <= end_high for te in sda_fall_on_high)
        if entry:
            found.append(("entry", tf))
        elif clock == 1 and len(prev_start) >= 1 and any(origin < tr0 < tf for tr0 in rises):
            # LOW before clock 1 of a later byte: the previous byte's ACK
            # has completed. Byte-level. Clock 1 of the first byte is just
            # the START hold and is bit-level if stretched.
            found.append(("byte", tf))
        elif clock == 1 and len([ts for ts in start_times if ts < tf]) > 1:
            found.append(("byte", tf))
        else:
            # After a START the first LOW is clock 1. A stretch there on a
            # later byte (rises already happened since the previous start's
            # first clock) is byte-level when nine clocks have completed.
            clocks_done = len([r for r in rises if origin < r <= tf])
            if clocks_done and clocks_done % 9 == 0:
                found.append(("byte", tf))
            else:
                found.append(("bit", tf))
    return found


def _check_ufm_ninth(case, samples, fail):
    """Every 9th sampled clock is driven HIGH. §3.2, Table 7."""
    # samples are every SCL rise. Group per START..STOP, 9 per byte.
    if not samples:
        fail.append("UFm produced no clocks")
        return
    # All ninth positions in the whole trace: 8, 17, 26, ... within each
    # run of clocks. A STOP does not add a rise. Count runs separated by
    # a gap is unnecessary: every byte is 9 clocks back to back.
    for i, (_t, level) in enumerate(samples):
        if (i % 9) == 8 and level != 1:
            fail.append("UFm 9th bit is not HIGH at clock %d" % (i + 1))


def inject_spike(trace, width_ns, push_pull=False):
    """Glitch SDA for width_ns during the first data HIGH where SDA is 1.

    Open-drain: the target pulls. Ultra Fast-mode: an input spike, not a
    second driver. Table 10, Table 13 and Table 15 tSP.
    """
    out = []
    done = False
    for i, rec in enumerate(trace):
        out.append(rec)
        if done or i + 1 >= len(trace):
            continue
        t, scl, sda, cs, cd, ts, td = rec
        t2 = trace[i + 1][0]
        idle = cd == (1 if push_pull else 0)
        if scl == 1 and sda == 1 and idle and td == 0 and (t2 - t) > width_ns + 2:
            mid = t + (t2 - t) // 2
            if push_pull:
                out.append((mid, 1, 0, cs, cd, 0, 0))
                out.append((mid + width_ns, 1, 1, cs, cd, 0, 0))
            else:
                out.append((mid, 1, 0, cs, cd, ts, 1))
                out.append((mid + width_ns, 1, 1, cs, cd, ts, 0))
            done = True
    return out
