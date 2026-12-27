"""I2C cases from UM10204 Rev. 7.0 (1 October 2021), docs/UM10204.pdf.

Tables 11, 13 and 15 for the five speed modes. Clock stretch from §3.1.5,
§3.1.9, §5.3.1, §5.3.2, §5.3.7 and Table 7. No RTL.

The shape follows verif/uart: one case per speed, a pad-level checker in
verif/i2c/models/i2c_model.py. These cases are the bench list; they are not
hooked into the cocotb RTL runner because that loads a program onto the engine.
"""

import math
from pathlib import Path
import sys

_MODELS_DIR = str(Path(__file__).resolve().parents[2] / "models")
if _MODELS_DIR not in sys.path:
    sys.path.insert(0, _MODELS_DIR)

from i2c_model import SLAVE, LaneRoles, check_role_host, check_trace, inject_spike, spec_trace

# Bench clock from the engine spec, same time base as the UART DIV values.
CLK_HZ = 60_000_000

# Table 11. Nanoseconds. f_max is the Table 11 fSCL maximum.
# tHD;DAT minimum for an I2C-bus device is 0. The 5.0 µs row is CBUS only.
FS = {
    "SM": dict(
        name="Standard-mode",
        table="Table 11",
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
        t_r_max=1_000,
        t_f_max=300,
        t_sp=None,
        push_pull=False,
    ),
    "FM": dict(
        name="Fast-mode",
        table="Table 11",
        f_max_khz=400,
        t_hd_sta=600,
        t_low=1_300,
        t_high=600,
        t_su_sta=600,
        t_hd_dat=0,
        t_su_dat=100,
        t_su_sto=600,
        t_buf=1_300,
        t_vd_dat=900,
        t_vd_ack=900,
        t_r_max=300,
        t_f_max=300,
        t_sp=50,
        push_pull=False,
    ),
    "FMP": dict(
        name="Fast-mode Plus",
        table="Table 11",
        f_max_khz=1_000,
        t_hd_sta=260,
        t_low=500,
        t_high=260,
        t_su_sta=260,
        t_hd_dat=0,
        t_su_dat=50,
        t_su_sto=260,
        t_buf=500,
        t_vd_dat=450,
        t_vd_ack=450,
        t_r_max=120,
        t_f_max=120,
        t_sp=50,
        push_pull=False,
    ),
}

# Table 13. Two load columns. No tBUF row; §5.3.2 returns to Fast-mode tBUF.
HS = {
    "HS100": dict(
        name="Hs-mode Cb=100 pF",
        table="Table 13",
        f_max_khz=3_400,
        t_hd_sta=160,
        t_low=160,
        t_high=60,
        t_su_sta=160,
        t_hd_dat=0,
        t_hd_dat_max=70,
        t_su_dat=10,
        t_su_sto=160,
        t_buf=None,
        t_r_max=80,
        t_f_max=80,
        trcl1_max=80,
        t_sp=10,
        push_pull=False,
        # §6.2 example that meets 3.4 Mbit/s once rise and fall are included.
        example_low=200,
        example_high=100,
    ),
    "HS400": dict(
        name="Hs-mode Cb=400 pF",
        table="Table 13",
        f_max_khz=1_700,
        t_hd_sta=160,
        t_low=320,
        t_high=120,
        t_su_sta=160,
        t_hd_dat=0,
        t_hd_dat_max=150,
        t_su_dat=10,
        t_su_sto=160,
        t_buf=None,
        t_r_max=160,
        t_f_max=160,
        trcl1_max=160,
        t_sp=10,
        push_pull=False,
        example_low=None,
        example_high=None,
    ),
}

# Table 15. Push-pull. Clock stretching is not possible (Table 7).
UFM = dict(
    name="Ultra Fast-mode",
    table="Table 15",
    f_max_khz=5_000,
    t_hd_sta=50,
    t_low=50,
    t_high=50,
    t_su_sta=50,
    t_hd_dat=10,
    t_su_dat=30,
    t_su_sto=50,
    t_buf=80,
    t_vd_dat=10,
    t_r_max=50,
    t_f_max=50,
    t_sp=10,
    push_pull=True,
)

LIMITS = {**FS, **HS, "UFM": UFM}

# §3.1.9: bit-level and byte-level stretch in F/S. Hs-mode only on byte level.
# §5.3.2: the t1-to-tH gap after the controller code may be stretched.
# Table 7: UFm stretching is not possible.
STRETCH = {
    "SM": frozenset({"bit", "byte"}),
    "FM": frozenset({"bit", "byte"}),
    "FMP": frozenset({"bit", "byte"}),
    "HS100": frozenset({"byte", "entry"}),
    "HS400": frozenset({"byte", "entry"}),
    "UFM": frozenset(),
}

# Table 11 note [4]. An Fm device that stretches on a Standard-mode bus
# presents the next bit this long before it releases SCL.
FM_ON_SM_SETUP_NS = 1_000 + 250


def clocks(ns):
    """Lane ticks of CLK_HZ that cover a spec minimum."""
    return math.ceil(ns * CLK_HZ / 1_000_000_000)


def period_ns(mode):
    """Shortest bit time that stays at or under fSCL max."""
    return math.ceil(1_000_000_000 / (LIMITS[mode]["f_max_khz"] * 1_000))


def _case(mode, name, steps, stretch, spec, **extra):
    row = dict(
        id="%s_%s" % (mode.lower(), name),
        mode=mode,
        steps=tuple(steps),
        stretch=stretch,
        legal=True,
        spec=spec,
    )
    row.update(extra)
    return row


def _fs_cases(mode):
    """Same protocol at every Table 11 speed. Timing comes from the mode."""
    spec = "§3.1.3–§3.1.6, §3.1.10; %s %s" % (LIMITS[mode]["table"], LIMITS[mode]["name"])
    hold = 3 * period_ns(mode)
    common = [
        _case(mode, "wr1", [("S",), ("AW", 0x50), ("DW", 0xA5), ("P",)], None, spec),
        _case(mode, "rd1", [("S",), ("AR", 0x50), ("DR", 0x3C, "NACK"), ("P",)], None, spec),
        _case(
            mode,
            "rdn",
            [("S",), ("AR", 0x50), ("DR", 0x3C, "ACK"), ("DR", 0xA5, "NACK"), ("P",)],
            None,
            spec + "; controller NACKs only the last read byte",
        ),
        _case(
            mode,
            "wr_sr_rd",
            [("S",), ("AW", 0x50), ("DW", 0x01), ("SR",), ("AR", 0x50), ("DR", 0x3C, "NACK"), ("P",)],
            None,
            spec + "; §3.1.4 repeated START, bus stays busy",
        ),
        _case(
            mode,
            "rd_sr_wr",
            [("S",), ("AR", 0x50), ("DR", 0x3C, "NACK"), ("SR",), ("AW", 0x50), ("DW", 0x01), ("P",)],
            None,
            spec + "; §3.1.10 NACK immediately before repeated START",
        ),
        _case(
            mode,
            "nack_addr",
            [("S",), ("AW", 0x50, "NACK"), ("P",)],
            None,
            "§3.1.6 NACK, no receiver; controller generates STOP",
        ),
        _case(
            mode,
            "nack_data",
            [("S",), ("AW", 0x50), ("DW", 0xA5, "NACK"), ("P",)],
            None,
            "§3.1.6 NACK during the transfer; controller generates STOP",
        ),
        _case(
            mode,
            "stretch_byte",
            [("S",), ("AW", 0x50), ("HOLD", "byte", hold), ("DW", 0xA5), ("P",)],
            "byte",
            "§3.1.5, §3.1.9 byte-level stretch after the ACK; §3.1.7 HIGH starts when SCL is released",
        ),
        _case(
            mode,
            "stretch_bit",
            [("S",), ("AW", 0x50), ("DW", 0xA5, None, ("bit", 4, hold)), ("P",)],
            "bit",
            "§3.1.9 bit-level stretch extends a clock LOW; controller waits until SCL is HIGH",
        ),
        _case(
            mode,
            "stretch_ack",
            [("S",), ("AW", 0x50, "ACK", ("bit", 8, hold)), ("DW", 0xA5), ("P",)],
            "bit",
            "§3.1.9 bit-level stretch on the ACK clock LOW, before that bit is sampled",
        ),
    ]
    return common


# tSP lives on the I/O-stage tables, not the bus-line tables.
TSP_TABLE = {
    "SM": "Table 10",
    "FM": "Table 10",
    "FMP": "Table 10",
    "HS100": "Table 12",
    "HS400": "Table 12",
    "UFM": "Table 14",
}


def _spike_case(mode):
    tsp = LIMITS[mode]["t_sp"]
    if tsp is None:
        return _case(
            mode,
            "spike",
            [("S",), ("AW", 0x50), ("DW", 0xA5), ("P",)],
            None,
            "Table 10 tSP is not specified for Standard-mode; a pulse on SDA during SCL HIGH is a real edge",
            spike_ns=40,
            spike_ignored=False,
        )
    return _case(
        mode,
        "spike",
        [("S",), ("AW", 0x50), ("DW", 0xA5), ("P",)],
        None,
        "%s tSP; pulses shorter than %d ns are suppressed" % (TSP_TABLE[mode], tsp),
        spike_ns=tsp - 1,
        spike_ignored=True,
    )


def _hs_cases(mode):
    spec = "§5.3.2, §6.2; %s" % LIMITS[mode]["name"]
    hold = 3 * period_ns(mode)
    # Controller code is Fast-mode (§5.3.2, before t1). Hs timing starts at Sr.
    code = [("S",), ("CODE", 0x08)]
    return [
        _case(mode, "wr1", code + [("SR",), ("AW", 0x50), ("DW", 0xA5), ("P",)], None, spec),
        _case(
            mode,
            "rd1",
            code + [("SR",), ("AR", 0x50), ("DR", 0x3C, "NACK"), ("P",)],
            None,
            spec + "; controller NACKs the last read byte",
        ),
        _case(
            mode,
            "stretch_byte",
            code + [("SR",), ("AW", 0x50), ("HOLD", "byte", hold), ("DW", 0xA5), ("P",)],
            "byte",
            "§5.3.1, §5.3.7 stretch only after the acknowledge; the following rise is trCL1, current source off",
        ),
        _case(
            mode,
            "stretch_entry",
            code + [("HOLD", "entry", hold), ("SR",), ("AW", 0x50), ("DW", 0xA5), ("P",)],
            "entry",
            "§5.3.2 the t1-to-tH interval after the controller-code NACK may be stretched",
        ),
        _case(
            mode,
            "sr_stays",
            code + [("SR",), ("AW", 0x50), ("DW", 0xA5), ("SR",), ("AW", 0x51), ("DW", 0x5A), ("P",)],
            None,
            "Figure 34 dotted Sr keeps Hs-mode; STOP is what returns the bus to F/S",
        ),
        _case(
            mode,
            "stop_to_fs",
            code + [("SR",), ("AW", 0x50), ("DW", 0xA5), ("P",), ("FS",), ("S",), ("AW", 0x50), ("DW", 0x01), ("P",)],
            None,
            "§5.3.2 after STOP the bus is Fast-mode again; tBUF is the Fast-mode minimum, 1.3 µs",
        ),
    ]


def _direction_cases(mode):
    """Several bytes and mixed direction. The I2C program stays the controller.

    A read moves SDA only. SCL stays with the program. §3.1.10.
    """
    hs = mode.startswith("HS")
    head = [("S",), ("CODE", 0x08), ("SR",)] if hs else [("S",)]
    text = "§3.1 and §3.1.10"

    def c(name, steps, detail):
        return _case(mode, name, steps, None, "%s; %s" % (text, detail))

    return [
        c(
            "wr_multi",
            head + [("AW", 0x50), ("DW", 0xA5), ("DW", 0x5A), ("DW", 0x01), ("P",)],
            "three write bytes, target ACKs each",
        ),
        c(
            "rd_multi",
            head + [("AR", 0x50), ("DR", 0x11, "ACK"), ("DR", 0x22, "ACK"), ("DR", 0x33, "NACK"), ("P",)],
            "three read bytes, controller ACKs all but the last",
        ),
        c(
            "rd_rd",
            head
            + [("AR", 0x50), ("DR", 0x11, "ACK"), ("DR", 0x22, "NACK"), ("P",)]
            + [("S",), ("AR", 0x50), ("DR", 0x44, "NACK"), ("P",)],
            "two reads, same controller, STOP between them",
        ),
        c(
            "wr_rd",
            head
            + [
                ("AW", 0x50), ("DW", 0xA5), ("DW", 0x5A), ("SR",),
                ("AR", 0x50), ("DR", 0x11, "ACK"), ("DR", 0x22, "NACK"), ("P",),
            ],
            "write two bytes, repeated START, read two; controller keeps SCL",
        ),
        c(
            "rd_wr",
            head
            + [
                ("AR", 0x50), ("DR", 0x11, "ACK"), ("DR", 0x22, "NACK"), ("SR",),
                ("AW", 0x50), ("DW", 0xA5), ("DW", 0x5A), ("P",),
            ],
            "read two, NACK, repeated START, write two",
        ),
        c(
            "wr_rd_wr",
            head
            + [
                ("AW", 0x50), ("DW", 0x01), ("DW", 0x02), ("SR",),
                ("AR", 0x50), ("DR", 0x11, "NACK"), ("SR",),
                ("AW", 0x50), ("DW", 0x03), ("DW", 0x04), ("P",),
            ],
            "write, read, write in one busy period; the program keeps SCL",
        ),
    ]


def all_cases():
    cases = []
    for mode in ("SM", "FM", "FMP"):
        cases.extend(_fs_cases(mode))
        cases.extend(_direction_cases(mode))
        cases.append(_spike_case(mode))
    cases.append(
        _case(
            "SM",
            "fm_device_stretch",
            [("S",), ("AW", 0x50), ("HOLD", "byte", 3 * period_ns("SM")), ("DW", 0xA5), ("P",)],
            "byte",
            "Table 11 note [4]: Fm device stretching on a Standard-mode bus, setup 1000+250 ns before release",
            setup_on_stretch_ns=FM_ON_SM_SETUP_NS,
        )
    )
    for mode in ("HS100", "HS400"):
        cases.extend(_hs_cases(mode))
        cases.extend(_direction_cases(mode))
        cases.append(_spike_case(mode))
    cases.append(
        _case(
            "HS100",
            "stretch_bit_illegal",
            [("S",), ("CODE", 0x08), ("SR",), ("AW", 0x50), ("DW", 0xA5, None, ("bit", 4, 3 * period_ns("HS100"))), ("P",)],
            "bit",
            "§3.1.9 and §5.3.1: bit-level stretch is not a legal Hs-mode handshake",
            legal=False,
        )
    )
    cases.append(
        _case(
            "UFM",
            "wr1",
            [("S",), ("AW", 0x50), ("DW", 0xA5), ("P",)],
            None,
            "§3.2, Table 7, Table 15; push-pull; 9th bit driven HIGH; write only",
        )
    )
    cases.append(
        _case(
            "UFM",
            "sr",
            [("S",), ("AW", 0x50), ("DW", 0xA5), ("SR",), ("AW", 0x51), ("DW", 0x5A), ("P",)],
            None,
            "§3.2.4 repeated START; still write-only, 9th bit driven HIGH",
        )
    )
    cases.append(
        _case(
            "UFM",
            "wr_multi",
            [("S",), ("AW", 0x50), ("DW", 0xA5), ("DW", 0x5A), ("DW", 0x01), ("P",)],
            None,
            "§3.2 several write bytes; each 9th bit driven HIGH",
        )
    )
    cases.append(
        _case(
            "UFM",
            "rd_multi",
            [("S",), ("AR", 0x50), ("DR", 0x11, "NACK"), ("P",)],
            None,
            "Table 7: a UFm target cannot transmit, so a read is a bad configuration",
            legal=False,
        )
    )
    cases.append(_spike_case("UFM"))
    cases.append(
        _case(
            "UFM",
            "stretch_not_possible",
            [("S",), ("AW", 0x50), ("HOLD", "byte", 3 * period_ns("UFM")), ("DW", 0xA5), ("P",)],
            "byte",
            "Table 7 and §3.2: a target cannot stretch USCL; the bench must not hold the clock",
            legal=False,
        )
    )
    # Table 9. The slower device on an unbridged section picks the timing row.
    cases.append(
        _case(
            "FM",
            "mix_hs_fast",
            [("S",), ("AW", 0x50), ("DW", 0xA5), ("P",)],
            None,
            "Table 9 Hs↔Fast on a shared section is capped at 400 kbit/s",
        )
    )
    cases.append(
        _case(
            "SM",
            "mix_hs_standard",
            [("S",), ("AW", 0x50), ("DW", 0xA5), ("P",)],
            None,
            "Table 9 Hs↔Standard is capped at 100 kbit/s",
        )
    )
    cases.append(
        _case(
            "SM",
            "mix_fast_standard",
            [("S",), ("AW", 0x50), ("DW", 0xA5), ("P",)],
            None,
            "Table 9 Fast↔Standard is capped at 100 kbit/s",
        )
    )
    return cases


CASES = all_cases()


def check_role_label_does_not_move_scl():
    """A disabled write of 0x18 = 2 changes the label only.

    Slave I2C is outside section 8. The write does not make the chip a target
    and does not move SCL. The loaded master program still produces the trace.
    """
    roles = LaneRoles()
    assert roles.enabled[0] == 0
    roles.write(0, SLAVE)
    assert roles.read(0) == 2
    assert (roles.rolemap() & 3) == 0b10
    base = next(c for c in CASES if c["id"] == "sm_wr1")
    labeled = dict(base, role=SLAVE)
    master = spec_trace(base, LIMITS)
    same = spec_trace(labeled, LIMITS)
    assert same == master
    failures = check_trace(labeled, same, LIMITS)
    assert not failures, failures


def check_catalog():
    ids = [c["id"] for c in CASES]
    assert len(ids) == len(set(ids)), ids
    for mode, allowed in STRETCH.items():
        seen = {c["stretch"] for c in CASES if c["mode"] == mode and c["stretch"] and c["legal"]}
        assert seen == allowed, (mode, seen, allowed)
    illegal = [c["id"] for c in CASES if not c["legal"]]
    assert set(illegal) == {
        "hs100_stretch_bit_illegal",
        "ufm_stretch_not_possible",
        "ufm_rd_multi",
    }, illegal
    check_role_host()
    check_role_label_does_not_move_scl()
    # Table floors used by the checker. Guard the numbers against edits.
    assert FS["SM"]["t_low"] == 4_700 and FS["SM"]["t_high"] == 4_000
    assert FS["FM"]["t_low"] == 1_300 and FS["FM"]["t_su_dat"] == 100
    assert FS["FMP"]["t_low"] == 500 and FS["FMP"]["f_max_khz"] == 1_000
    assert HS["HS100"]["f_max_khz"] == 3_400 and HS["HS100"]["t_high"] == 60
    assert HS["HS400"]["f_max_khz"] == 1_700 and HS["HS400"]["t_low"] == 320
    assert UFM["f_max_khz"] == 5_000 and UFM["t_buf"] == 80 and UFM["push_pull"]
    assert FM_ON_SM_SETUP_NS == 1_250
    for case in CASES:
        if not case["legal"]:
            continue
        trace = spec_trace(case, LIMITS)
        failures = check_trace(case, trace, LIMITS)
        assert not failures, (case["id"], failures)
        if case.get("spike_ns"):
            spiked = inject_spike(trace, case["spike_ns"], LIMITS[case["mode"]]["push_pull"])
            spiked_fail = check_trace(case, spiked, LIMITS)
            if case["spike_ignored"]:
                assert not spiked_fail, (case["id"], spiked_fail)
            else:
                # No tSP in Standard-mode, so the pulse is a real START/STOP.
                assert spiked_fail, case["id"]
    for case in CASES:
        if case["legal"]:
            continue
        trace = spec_trace(case, LIMITS)
        failures = check_trace(case, trace, LIMITS)
        assert failures, case["id"]


def test_i2c_catalog():
    check_catalog()


if __name__ == "__main__":
    check_catalog()
    legal = [c for c in CASES if c["legal"]]
    print("%d cases, %d legal" % (len(CASES), len(legal)))
    for case in CASES:
        mark = "legal" if case["legal"] else "not legal"
        print("%-28s %-6s %-5s %s" % (case["id"], case["mode"], mark, case["spec"]))
