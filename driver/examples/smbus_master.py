"""SMBus master example (lane 0 open-drain: SCL=uio0, SDA=uio1; needs pull-ups).

  python3 examples/smbus_master.py --op write           # dry run (mock)

The write program uses the bench's scaled 35 us clock-low timeout
(TIMEOUT_SCALE=1000); TX FIFO preload format is documented in
verif/smbus/prog/smbus_prog.py. PEC is host-computed (isa.crc8_smbus_pec)
and shifted as a program byte. Bench: verif/smbus.
"""

import argparse

from _common import add_transport_args, run_program


def main():
    ap = argparse.ArgumentParser(description="SMBus master example")
    ap.add_argument("--op", choices=["write", "receive"], default="write")
    add_transport_args(ap)
    args = ap.parse_args()
    run_program(args, f"smbus-{args.op}")
    print("note: stage TX FIFO bytes per smbus_prog preload layout before enable on hardware")


if __name__ == "__main__":
    main()
