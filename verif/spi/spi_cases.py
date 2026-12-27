"""SPI Master case catalog following the i2c_cases.py / test/uart layout.

Six required runs plus optional LSB-first and negative fault-injection cases.
Run `python spi_cases.py` for standalone spec-trace validation (no RTL).
"""

from spi_model import check_trace, inject_fault, spec_trace
from spi_prog import half_period_clocks


def _case(cid, mode, div, mosi_frames, miso_frames, spec, msb_first=True, legal=True, fault=None):
    return dict(
        id=cid,
        mode=mode,
        div=div,
        half_wait=half_period_clocks(div),
        mosi_frames=tuple(mosi_frames),
        miso_frames=tuple(miso_frames),
        msb_first=msb_first,
        legal=legal,
        fault=fault,
        spec=spec,
    )


def all_cases():
    cases = [
        _case("spi_mode0_echo", 0, 1, (0x80, 0x01), (0x01, 0x80), "Mode 0 CPOL=0 CPHA=0 echo 0x80->0x01 @ 6 MHz"),
        _case("spi_mode1_echo", 1, 1, (0x80, 0x01), (0x01, 0x80), "Mode 1 CPOL=0 CPHA=1 echo 0x80->0x01 @ 6 MHz"),
        _case("spi_mode2_echo", 2, 1, (0x80, 0x01), (0x01, 0x80), "Mode 2 CPOL=1 CPHA=0 echo 0x80->0x01 @ 6 MHz"),
        _case("spi_mode3_echo", 3, 1, (0x80, 0x01), (0x01, 0x80), "Mode 3 CPOL=1 CPHA=1 echo 0x80->0x01 @ 6 MHz"),
        _case("spi_mode0_6mhz_00_ff", 0, 1, (0x00, 0xFF), (0xFF, 0x00), "Mode 0 fast wait T=5 (6 MHz) 0x00->0xFF"),
        _case("spi_mode0_6mhz_ff_00", 0, 1, (0xFF, 0x00), (0x00, 0xFF), "Mode 0 fast wait T=5 (6 MHz) 0xFF->0x00"),
        _case("spi_mode0_2mhz_00_ff", 0, 3, (0x00, 0xFF), (0xFF, 0x00), "Mode 0 slow wait T=15 (2 MHz) 0x00->0xFF"),
        _case("spi_mode0_2mhz_ff_00", 0, 3, (0xFF, 0x00), (0x00, 0xFF), "Mode 0 slow wait T=15 (2 MHz) 0xFF->0x00"),
        _case(
            "spi_mode0_lsb_optional",
            0,
            1,
            (0x80, 0x01),
            (0x01, 0x80),
            "Optional LSB-first Mode 0 echo",
            msb_first=False,
        ),
    ]

    fault_specs = (
        ("neg_mosi_sample_edge", "mosi_change_on_sample", "MOSI changes on sample edge"),
        ("neg_mosi_late_setup", "mosi_late_setup", "MOSI unstable inside setup window"),
        ("neg_sclk_cs_high", "sclk_edge_cs_high", "SCLK toggles while CS high"),
        ("neg_sclk_not_idle", "sclk_not_idle_at_cs_rise", "SCLK not idle before CS rises"),
        ("neg_half_period", "half_period_mismatch", "Half-period violates wait +/- 1 clk"),
        ("neg_freq_range", "freq_out_of_range", "SCLK frequency below 1 MHz"),
        ("neg_miso_oe", "miso_oe_driven", "DUT drives MISO output enable"),
        ("neg_missing_edge", "missing_sample_edge", "Frame has fewer than 8 sample edges"),
        ("neg_stuck_mosi", "stuck_mosi", "Stuck MOSI fails 0x80/0xFF"),
    )
    for cid, fault, desc in fault_specs:
        cases.append(
            _case(
                cid,
                0,
                1,
                (0x80, 0x01),
                (0x01, 0x80),
                desc,
                legal=False,
                fault=fault,
            )
        )
    return cases


CASES = all_cases()


def check_catalog():
    ids = [c["id"] for c in CASES]
    assert len(ids) == len(set(ids)), ids

    for case in CASES:
        trace = spec_trace(case)
        if case["legal"]:
            failures = check_trace(case, trace)
            assert not failures, (case["id"], failures)
        else:
            bad_trace = inject_fault(trace, case["fault"])
            failures = check_trace(case, bad_trace)
            assert failures, f"Negative case {case['id']} unexpectedly passed"

    # Cross-check wrong bit-order detection: LSB-first trace must fail MSB-first checker
    lsb_case = next(c for c in CASES if c["id"] == "spi_mode0_lsb_optional")
    msb_case = next(c for c in CASES if c["id"] == "spi_mode0_echo")
    assert check_trace(msb_case, spec_trace(lsb_case)), "Bit-order mismatch should fail"


if __name__ == "__main__":
    check_catalog()
    legal = [c for c in CASES if c["legal"]]
    print(f"{len(CASES)} cases, {len(legal)} legal")
    for c in CASES:
        mark = "legal" if c["legal"] else "not legal"
        print(f"{c['id']:<26} mode={c['mode']} T={c['half_wait']:<2} {mark:<9} {c['spec']}")
