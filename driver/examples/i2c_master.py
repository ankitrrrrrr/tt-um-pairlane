"""I2C master example (100 kHz, lane 0 open-drain: SDA=uio0, SCL=uio1; needs pull-ups).

  python3 examples/i2c_master.py                        # dry run (mock)

The i2c_rw_program TX FIFO format is the case encoding defined in
verif/i2c/prog/i2c_prog.py (encode_case_fifo); this example loads the words
and lane config, payload staging follows that encoding. Bench: verif/i2c.
"""

import argparse

from _common import add_transport_args, run_program


def main():
    ap = argparse.ArgumentParser(description="I2C master example")
    add_transport_args(ap)
    args = ap.parse_args()
    run_program(args, "i2c-rw-100k")
    print("note: stage TX FIFO bytes with i2c_prog.encode_case_fifo(case) before enable on hardware")


if __name__ == "__main__":
    main()
