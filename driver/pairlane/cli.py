"""Unified assembler/load CLI: `python -m pairlane ...`.

Subcommands:
  list                                  registered programs + lane configs
  assemble <name> [--format hex|words|json]
  assemble-module <path.py>:<func>     any verif/*_prog.py zero-arg builder
  load <name> --mock|--spidev DEV|--serial PORT
  id   --mock|--spidev DEV|--serial PORT

`load`/`id` without a transport perform a dry run against MockTransport and
print the host transactions instead of touching hardware.
"""

import argparse
import json
import sys

from . import programs
from .host import MockTransport, Pairlane, SerialBridgeTransport, SpiDevTransport


def _format(words, fmt):
    if fmt == "json":
        return json.dumps(words)
    if fmt == "words":
        return " ".join(str(w) for w in words)
    return "\n".join(f"{w:04x}" for w in words)


def _open_transport(args):
    if args.spidev:
        return SpiDevTransport(args.spidev, sck_hz=args.speed)
    if args.serial:
        return SerialBridgeTransport(args.serial, sck_hz=args.speed)
    return MockTransport(sck_hz=args.speed)


def _cmd_list(_args):
    for name in programs.available():
        p = programs.build(name)
        extra = " gang" if p.gang else ""
        print(f"{p.name:18s} lane{p.lane} div={p.div:<6} pinsel=0x{p.pinsel:02x} "
              f"pinmode=0x{p.pinmode:02x} shift_dir={p.shift_dir}{extra}  {p.description}")
    return 0


def _cmd_assemble(args):
    words = programs.build(args.name).words
    print(_format(words, args.format))
    return 0


def _cmd_assemble_module(args):
    relpath, _, func = args.target.partition(":")
    if not func:
        print("usage: assemble-module <path.py>:<builder>", file=sys.stderr)
        return 2
    words = programs.assemble_module(relpath, func)
    print(_format(words, args.format))
    return 0


def _cmd_load(args):
    prog = programs.build(args.name)
    transport = _open_transport(args)
    host = Pairlane(transport)
    host.begin()
    try:
        if not args.mock:
            host.verify_id()
        programs.load_on(host, prog)
    finally:
        host.end()
    if args.mock or (not args.spidev and not args.serial):
        print(f"# {prog.name}: {len(prog.words)} words, lane {prog.lane}, "
              f"div {prog.div}, pinsel 0x{prog.pinsel:02x}, {len(transport.transactions)} host words (mock)")
        for w in transport.transactions:
            print(f"{w:08x}")
    else:
        print(f"loaded {prog.name} ({len(prog.words)} words) on lane {prog.lane}")
    return 0


def _cmd_id(args):
    transport = _open_transport(args)
    host = Pairlane(transport)
    host.begin()
    try:
        dev_id = host.read_id()
    finally:
        host.end()
    print(f"ID=0x{dev_id:04x}" + ("" if dev_id == 0x5031 else "  (expected 0x5031)"))
    return 0 if dev_id == 0x5031 else 1


def main(argv=None):
    ap = argparse.ArgumentParser(prog="pairlane", description="pair-lane assembler + host driver")
    sub = ap.add_subparsers(dest="cmd", required=True)

    sub.add_parser("list", help="list registered lane programs")

    p = sub.add_parser("assemble", help="assemble a registered program")
    p.add_argument("name")
    p.add_argument("--format", choices=["hex", "words", "json"], default="hex")
    p.set_defaults(fn=_cmd_assemble)

    p = sub.add_parser("assemble-module", help="assemble a *_prog.py builder: path.py:function")
    p.add_argument("target")
    p.add_argument("--format", choices=["hex", "words", "json"], default="hex")
    p.set_defaults(fn=_cmd_assemble_module)

    for name, fn in (("load", _cmd_load), ("id", _cmd_id)):
        p = sub.add_parser(name, help="load a program / read device ID over a transport")
        if name == "load":
            p.add_argument("name")
        g = p.add_mutually_exclusive_group()
        g.add_argument("--mock", action="store_true", help="dry run against MockTransport (default)")
        g.add_argument("--spidev", metavar="DEV", help="Linux spidev device, e.g. /dev/spidev0.0")
        g.add_argument("--serial", metavar="PORT", help="USB serial bridge port, e.g. /dev/ttyACM0")
        p.add_argument("--speed", type=int, default=1_000_000, help="host SCK Hz (cap 2000000 initially)")
        p.set_defaults(fn=fn)

    sub.choices["list"].set_defaults(fn=_cmd_list)
    args = ap.parse_args(argv)
    return args.fn(args)


if __name__ == "__main__":
    raise SystemExit(main())
