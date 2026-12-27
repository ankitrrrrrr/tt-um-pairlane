"""UART TX example (8N1, lane 0, Q=TX on uio[0]; 9600 or 115200 baud).

  python3 examples/uart_tx.py --data "Hello"            # dry run (mock)
  python3 examples/uart_tx.py --baud 115200 --serial /dev/ttyACM0 --data 55AA

Bench proof: verif/uart (stored passing, test/results_uart.xml).
"""

import argparse

from _common import add_transport_args, parse_hex_bytes, run_program


def main():
    ap = argparse.ArgumentParser(description="UART TX example")
    ap.add_argument("--baud", type=int, choices=[9600, 115200], default=9600)
    ap.add_argument("--data", default="55", help="hex bytes (55AA) or plain text with --text")
    ap.add_argument("--text", action="store_true", help="treat --data as ASCII text")
    add_transport_args(ap)
    args = ap.parse_args()
    payload = args.data.encode() if args.text else parse_hex_bytes(args.data)
    run_program(args, f"uart-tx-{args.baud}", tx_bytes=payload[:4])  # TX FIFO depth is 4
    if len(payload) > 4:
        print("note: TX FIFO holds 4 bytes; preload was capped (bench preloads per frame)")


if __name__ == "__main__":
    main()
