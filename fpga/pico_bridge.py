"""MicroPython USB serial bridge. Pass configured machine.SPI and CS Pin.
Configure SPI at 1 MHz, mode 0, 8-bit MSB first. CS must start high.
"""
import sys


def serve(spi, cs, source=sys.stdin, sink=sys.stdout):
    response = bytearray(4)
    cs.value(1)
    selected = False
    try:
        for line in source:
            cmd = line.strip()
            if cmd in ("CS0", "CS1"):
                selected = cmd == "CS0"
                cs.value(0 if selected else 1)
            elif selected and len(cmd) == 8 and all(c in "0123456789ABCDEF" for c in cmd):
                spi.write_readinto(bytes.fromhex(cmd), response)
                sink.write("%08X\n" % int.from_bytes(response, "big"))
                sink.flush()
            else:
                selected = False
                cs.value(1)
                sink.write("ERR\n")
                sink.flush()
    finally:
        cs.value(1)
