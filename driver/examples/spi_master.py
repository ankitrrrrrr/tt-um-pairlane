"""SPI master example, modes 0-3 (lane 2 gang: CS=uio0, MOSI=uio1, MISO=uio2, SCLK=uio3).

  python3 examples/spi_master.py --mode 0 --mosi 80     # dry run (mock)
  python3 examples/spi_master.py --mode 3 --serial /dev/ttyACM0 --mosi A5

Bench proof: verif/spi (spi_prog.spi_program; gang load order in load_on).
"""

import argparse

from _common import add_transport_args, parse_hex_bytes, run_program


def main():
    ap = argparse.ArgumentParser(description="SPI master example")
    ap.add_argument("--mode", type=int, choices=[0, 1, 2, 3], default=0)
    ap.add_argument("--mosi", default="80", help="first MOSI byte (hex)")
    add_transport_args(ap)
    args = ap.parse_args()
    payload = parse_hex_bytes(args.mosi)
    run_program(args, f"spi-mode{args.mode}", tx_bytes=payload[:1])


if __name__ == "__main__":
    main()
