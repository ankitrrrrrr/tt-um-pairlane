"""Shared plumbing for driver/examples: transport selection + load order.

Load order matters (SPEC section 2): a lane's imem/CSRs/TX pushes are only
accepted while the lane is disabled, so preload bytes go in before enable.
"""

import argparse
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from pairlane import MockTransport, Pairlane, SerialBridgeTransport, SpiDevTransport, programs


def add_transport_args(ap):
    ap.add_argument("--mock", action="store_true", help="dry run against MockTransport (default)")
    ap.add_argument("--spidev", metavar="DEV", help="Linux spidev device, e.g. /dev/spidev0.0")
    ap.add_argument("--serial", metavar="PORT", help="USB serial bridge port, e.g. /dev/ttyACM0")
    ap.add_argument("--speed", type=int, default=1_000_000,
                    help="host SCK Hz; initial cap 2000000 at 60 MHz clk (host_spi.v synchronizers)")


def open_pairlane(args):
    if args.spidev and not args.mock:
        transport = SpiDevTransport(args.spidev, sck_hz=args.speed)
    elif args.serial and not args.mock:
        transport = SerialBridgeTransport(args.serial, sck_hz=args.speed)
    else:
        transport = MockTransport(sck_hz=args.speed)
    return Pairlane(transport), transport


def run_program(args, prog_name, tx_bytes=()):
    prog = programs.build(prog_name)
    prog.preload = list(tx_bytes) + list(prog.preload)
    host, transport = open_pairlane(args)
    host.begin()
    try:
        if not isinstance(transport, MockTransport):
            host.verify_id()
        programs.load_on(host, prog)
    finally:
        host.end()
    mode = "mock" if isinstance(transport, MockTransport) else "hardware"
    print(f"{prog_name}: loaded {len(prog.words)} words on lane {prog.lane} "
          f"(div={prog.div}, pinsel=0x{prog.pinsel:02x}) via {mode}; "
          f"{len(getattr(transport, 'transactions', []))} host words")
    return host, transport, prog


def parse_hex_bytes(text):
    text = text.replace(" ", "").replace(",", "")
    if text.lower().startswith("0x"):
        text = text[2:]
    if len(text) % 2:
        text = "0" + text
    return bytes.fromhex(text) if text else b""
