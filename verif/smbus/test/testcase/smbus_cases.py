"""SMBus 100 kHz case catalog and pad-level self-check.

Ten master protocols without PEC, one Process Call with PEC (CRC-8 = 0xD1),
address/data-NACK negatives, 1/5/32-byte Block Read, short clock stretch,
and scaled clock-low timeout driven by TIMEOUT_SCALE in
verif/smbus/prog/smbus_prog.py.
"""

from pathlib import Path
import sys

_SMBUS_DIR = Path(__file__).resolve().parents[2]
for _p in (_SMBUS_DIR / "models", _SMBUS_DIR / "prog"):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

from smbus_model import (
    STATUS_NACK,
    STATUS_OK,
    STATUS_TIMEOUT,
    check_smbus_trace,
    crc8_pec,
    smbus_trace,
)
from smbus_prog import TIMEOUT_MS, TIMEOUT_SCALE, TIMEOUT_US

ADDR = 0x50
TIMEOUT_LIMIT_NS = (TIMEOUT_MS * 1_000_000) // TIMEOUT_SCALE  # 35_000 ns
SHORT_HOLD_NS = 15_000
LONG_HOLD_NS = 50_000


def _case(cid, kind, steps, expected_status=STATUS_OK, **extra):
    row = dict(
        id=cid,
        kind=kind,
        steps=tuple(steps),
        expected_status=expected_status,
        pec=False,
        block_kind=None,
    )
    row.update(extra)
    return row


def all_cases():
    # 1. Quick (W and R)
    cases = [
        _case("quick_write", "quick", [("S",), ("AW", ADDR), ("P",)], rw=0),
        _case("quick_read", "quick", [("S",), ("AR", ADDR), ("P",)], rw=1),
        # 2. Send Byte
        _case("send_byte", "send_byte", [("S",), ("AW", ADDR), ("DW", 0xA5), ("P",)]),
        # 3. Receive Byte
        _case("receive_byte", "receive_byte", [("S",), ("AR", ADDR), ("DR", 0x5A, "NACK"), ("P",)]),
        # 4. Write Byte
        _case("write_byte", "write_byte", [("S",), ("AW", ADDR), ("DW", 0x12), ("DW", 0x34), ("P",)]),
        # 5. Read Byte
        _case(
            "read_byte",
            "read_byte",
            [("S",), ("AW", ADDR), ("DW", 0x12), ("SR",), ("AR", ADDR), ("DR", 0x78, "NACK"), ("P",)],
        ),
        # 6. Write Word (low byte first)
        _case(
            "write_word",
            "write_word",
            [("S",), ("AW", ADDR), ("DW", 0x20), ("DW", 0x34), ("DW", 0x12), ("P",)],
        ),
        # 7. Read Word (low byte first)
        _case(
            "read_word",
            "read_word",
            [
                ("S",), ("AW", ADDR), ("DW", 0x20), ("SR",), ("AR", ADDR),
                ("DR", 0xCD, "ACK"), ("DR", 0xAB, "NACK"), ("P",),
            ],
        ),
        # 8. Process Call (low first on both write and read)
        _case(
            "process_call",
            "process_call",
            [
                ("S",), ("AW", ADDR), ("DW", 0x30), ("DW", 0x11), ("DW", 0x22), ("SR",),
                ("AR", ADDR), ("DR", 0x33, "ACK"), ("DR", 0x44, "NACK"), ("P",),
            ],
        ),
        # 9. Block Write (N = 1 and N in 2..32)
        _case(
            "block_write_1",
            "block_write",
            [("S",), ("AW", ADDR), ("DW", 0x41), ("DW", 1), ("DW", 0x99), ("P",)],
            block_kind="write",
        ),
        _case(
            "block_write_5",
            "block_write",
            [("S",), ("AW", ADDR), ("DW", 0x42), ("DW", 5)]
            + [("DW", 0x10 + i) for i in range(5)]
            + [("P",)],
            block_kind="write",
        ),
        _case(
            "block_write_32",
            "block_write",
            [("S",), ("AW", ADDR), ("DW", 0x43), ("DW", 32)]
            + [("DW", (0x80 + i) & 0xFF) for i in range(32)]
            + [("P",)],
            block_kind="write",
        ),
        # 10. Block Read (minimum, representative, and maximum N = 32)
        _case(
            "block_read_1",
            "block_read",
            [
                ("S",), ("AW", ADDR), ("DW", 0x51), ("SR",), ("AR", ADDR),
                ("DR", 1, "ACK"), ("DR", 0xE1, "NACK"), ("P",),
            ],
            block_kind="read",
        ),
        _case(
            "block_read_5",
            "block_read",
            [("S",), ("AW", ADDR), ("DW", 0x52), ("SR",), ("AR", ADDR), ("DR", 5, "ACK")]
            + [("DR", 0xB0 + i, "ACK" if i < 4 else "NACK") for i in range(5)]
            + [("P",)],
            block_kind="read",
        ),
        _case(
            "block_read_32",
            "block_read",
            [("S",), ("AW", ADDR), ("DW", 0x53), ("SR",), ("AR", ADDR), ("DR", 32, "ACK")]
            + [("DR", (0xC0 + i) & 0xFF, "ACK" if i < 31 else "NACK") for i in range(32)]
            + [("P",)],
            block_kind="read",
        ),
    ]

    # PEC case: Process Call addr=0x50, cmd=0x40, write=0x2211, read=0x4433 -> PEC 0xD1.
    pec_wire = [0xA0, 0x40, 0x11, 0x22, 0xA1, 0x33, 0x44]
    pec_byte = crc8_pec(pec_wire)
    assert pec_byte == 0xD1
    cases.append(
        _case(
            "process_call_pec",
            "process_call_pec",
            [
                ("S",), ("AW", ADDR), ("DW", 0x40), ("DW", 0x11), ("DW", 0x22), ("SR",),
                ("AR", ADDR), ("DR", 0x33, "ACK"), ("DR", 0x44, "ACK"), ("DR", pec_byte, "NACK"), ("P",),
            ],
            pec=True,
        )
    )

    # Negative: Address NACK -> STOP, pads released, NACK status.
    cases.append(
        _case(
            "nack_addr",
            "nack_addr",
            [("S",), ("AW", ADDR, "NACK"), ("P",)],
            expected_status=STATUS_NACK,
        )
    )

    # Negative: target NACKs a data byte; controller issues STOP and reports NACK.
    cases.append(
        _case(
            "nack_data",
            "write_byte",
            [("S",), ("AW", ADDR), ("DW", 0x6D, "NACK"), ("P",)],
            expected_status=STATUS_NACK,
        )
    )

    # Scaled clock-low timeout: two holds around TIMEOUT_LIMIT_NS (35 us at scale 1000).
    cases.append(
        _case(
            "stretch_short",
            "stretch_short",
            [("S",), ("AW", ADDR), ("HOLD", "bit", SHORT_HOLD_NS), ("DW", 0x55), ("P",)],
            expected_status=STATUS_OK,
            hold_ns=SHORT_HOLD_NS,
        )
    )
    cases.append(
        _case(
            "clock_low_timeout",
            "clock_low_timeout",
            [("S",), ("AW", ADDR), ("HOLD", "bit", LONG_HOLD_NS), ("DW", 0x55), ("P",)],
            expected_status=STATUS_TIMEOUT,
            hold_ns=LONG_HOLD_NS,
        )
    )
    return cases


CASES = all_cases()


def check_catalog():
    assert TIMEOUT_US == 35
    assert TIMEOUT_LIMIT_NS == 35_000
    ids = [c["id"] for c in CASES]
    assert len(ids) == len(set(ids)), ids

    for case in CASES:
        trace, status = smbus_trace(case, timeout_limit_ns=TIMEOUT_LIMIT_NS)
        failures = check_smbus_trace(case, trace, status, timeout_limit_ns=TIMEOUT_LIMIT_NS)
        assert not failures, (case["id"], failures)

    # Negative checker guards:
    # 1. Master ACK on last read byte instead of NACK must fail.
    bad_read = _case(
        "bad_read_ack",
        "read_byte",
        [("S",), ("AW", ADDR), ("DW", 0x12), ("SR",), ("AR", ADDR), ("DR", 0x78, "ACK"), ("P",)],
    )
    bad_trace, bad_status = smbus_trace(bad_read, timeout_limit_ns=TIMEOUT_LIMIT_NS)
    assert check_smbus_trace(bad_read, bad_trace, bad_status)

    # 2. Program ignoring address NACK and writing data anyway must fail.
    nack_case = next(c for c in CASES if c["id"] == "nack_addr")
    ignored_nack = _case("ignored", "write_byte", [("S",), ("AW", ADDR, "NACK"), ("DW", 0x12), ("P",)])
    ig_trace, _ = smbus_trace(ignored_nack, timeout_limit_ns=TIMEOUT_LIMIT_NS)
    assert check_smbus_trace(nack_case, ig_trace, STATUS_NACK)

    # 3. Timeout case with a second START after timeout must fail.
    to_case = next(c for c in CASES if c["id"] == "clock_low_timeout")
    normal_trace, _ = smbus_trace(next(c for c in CASES if c["id"] == "send_byte"), timeout_limit_ns=TIMEOUT_LIMIT_NS)
    assert check_smbus_trace(to_case, normal_trace, STATUS_TIMEOUT, timeout_limit_ns=TIMEOUT_LIMIT_NS)


def test_smbus_catalog():
    check_catalog()


if __name__ == "__main__":
    check_catalog()
    print(f"{len(CASES)} SMBus cases passed (TIMEOUT_SCALE={TIMEOUT_SCALE}, limit={TIMEOUT_US} us)")
    for c in CASES:
        print(f"  {c['id']:20s} {c['kind']:16s} status={c['expected_status']:#04x}")
