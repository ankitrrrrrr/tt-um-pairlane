"""UART RX example (8N1, lane 1, P=RX on uio[1], mid-bit sampling).

  python3 examples/uart_rx.py --baud 115200            # dry run (mock)

On hardware the lane pushes received bytes to its RX FIFO; poll with
Pairlane.rx_count()/pop_rx(). Bench proof: verif/uart.
"""

import argparse

from _common import add_transport_args, run_program


def main():
    ap = argparse.ArgumentParser(description="UART RX example")
    ap.add_argument("--baud", type=int, choices=[9600, 115200], default=115200)
    add_transport_args(ap)
    args = ap.parse_args()
    run_program(args, f"uart-rx-{args.baud}")


if __name__ == "__main__":
    main()
