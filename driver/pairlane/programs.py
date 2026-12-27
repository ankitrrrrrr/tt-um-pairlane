"""Registry of lane programs: the unified assembler surface over verif/*_prog.py.

Each entry wraps an existing, bench-verified program builder and carries the
lane configuration its cocotb bench uses (div/pinsel/pinmode/shift_dir), so
the same word list runs under cocotb, in the driver examples, and — via the
identical host transactions — on FPGA/silicon. Builders are imported lazily
by file path so assembling one protocol never requires another's imports.

CAN TX uses a host-encoded frame and samples ACK on the lane.
"""

import importlib.util
import sys
from dataclasses import dataclass, field
from pathlib import Path

from . import isa

ROOT = Path(__file__).resolve().parents[2]  # protocol-emulator/


@dataclass
class Program:
    name: str
    description: str
    words: list
    lane: int = 0
    div: int = 1
    pinsel: int = 0
    pinmode: int = 0
    shift_dir: int = 0
    gang: bool = False
    gang_pinsel: int = None  # lane 3 PINSEL when gang=True
    preload: list = field(default_factory=list)  # TX FIFO bytes to push while disabled


def load_builder(relpath, funcname):
    """Import `funcname` from a *_prog.py file by path (verif layout on sys.path)."""
    path = ROOT / relpath
    if not path.is_file():
        raise FileNotFoundError(f"program builder not found: {path}")
    mod_name = f"_pairlane_prog_{path.stem}_{abs(hash((str(path), funcname))) % 10**8}"
    spec = importlib.util.spec_from_file_location(mod_name, path)
    mod = importlib.util.module_from_spec(spec)
    for extra in (path.parent, ROOT / "test"):
        if str(extra) not in sys.path:
            sys.path.insert(0, str(extra))
    spec.loader.exec_module(mod)
    return getattr(mod, funcname)


def assemble_module(relpath, funcname):
    """Assemble any zero-arg *_prog builder (CLI `assemble-module`)."""
    words = load_builder(relpath, funcname)()
    return isa.validate_program(words)


def _build(name):
    if name == "can-tx-host":
        from .can_tx import transmit
        return Program(name, "CAN 1 Mbps host-encoded ID 0x123, ACK sample on Q",
                       transmit(0x123), div=30, pinsel=0x10)
    if name == "onewire-reset":
        from .onewire import reset_presence
        return Program(name, "1-Wire reset and presence sample on uio0",
                       reset_presence(), div=300, pinsel=0x10, pinmode=1)
    if name == "uart-tx-9600" or name == "uart-tx-115200":
        baud = 9600 if name.endswith("9600") else 115200
        words = load_builder("verif/uart/prog/uart_prog.py", "tx_bytes_program")()
        n = load_builder("verif/uart/prog/uart_prog.py", "bit_clocks")(baud)
        return Program(
            name=name,
            description=f"UART TX 8N1 LSB-first at {baud} baud (lane 0 Q=TX, verif/uart)",
            words=isa.validate_program(words),
            lane=0,
            div=n,
            pinsel=(0 << 4) | 2,  # uart_prog.TX_PINSEL
        )
    if name in ("uart-rx-9600", "uart-rx-115200"):
        baud = 9600 if name.endswith("9600") else 115200
        n = load_builder("verif/uart/prog/uart_prog.py", "bit_clocks")(baud)
        prog, div, preload = load_builder("verif/uart/prog/uart_prog.py", "rx_plan")(n)
        return Program(
            name=name,
            description=f"UART RX 8N1 mid-bit sample at {baud} baud (lane 1 P=RX, verif/uart)",
            words=isa.validate_program(prog),
            lane=1,
            div=div,
            pinsel=(3 << 4) | 1,  # uart_prog.RX_PINSEL
            preload=[] if preload is None else [preload],
        )
    if name.startswith("spi-mode"):
        mode = int(name[-1])
        words = load_builder("verif/spi/spi_prog.py", "spi_program")(mode)
        return Program(
            name=name,
            description=f"SPI master mode {mode}, MSB first (lane 2 gang: CS/SCLK/MOSI/MISO on uio[0:3], verif/spi)",
            words=isa.validate_program(words),
            lane=2,
            div=1,
            pinsel=(3 << 4) | 0,  # spi_prog.LANE2_PINSEL: P=CS uio0, Q=SCLK uio3
            gang=True,
            gang_pinsel=(2 << 4) | 1,  # spi_prog.LANE3_PINSEL: P=MOSI uio1, Q=MISO uio2
            shift_dir=1,
        )
    if name == "i2c-rw-100k":
        words = load_builder("verif/i2c/prog/i2c_prog.py", "i2c_rw_program")()
        return Program(
            name=name,
            description="I2C master 100 kHz R/W, open-drain P=SDA uio0 Q=SCL uio1 (lane 0, verif/i2c)",
            words=isa.validate_program(words),
            lane=0,
            div=25,  # i2c_prog.DIV_SM
            pinsel=(1 << 4) | 0,  # i2c_prog.I2C_PINSEL
            pinmode=0x03,
            shift_dir=1,
        )
    if name == "smbus-write":
        words = load_builder("verif/smbus/prog/smbus_prog.py", "smbus_write_program")()
        return Program(
            name=name,
            description="SMBus master write (scaled 35 us clock-low timeout), open-drain (lane 0, verif/smbus)",
            words=isa.validate_program(words),
            lane=0,
            div=30,  # smbus_prog.DIV_HALF_US at the default TIMEOUT_SCALE
            pinsel=(1 << 4) | 0,  # smbus_prog.SMBUS_PINSEL: P=SCL uio0, Q=SDA uio1
            pinmode=0x03,
            shift_dir=1,
        )
    if name == "smbus-receive":
        words = load_builder("verif/smbus/prog/smbus_prog.py", "smbus_receive_program")()
        return Program(
            name=name,
            description="SMBus master receive/Quick-read, open-drain (lane 0, verif/smbus)",
            words=isa.validate_program(words),
            lane=0,
            div=60,  # smbus_prog.DIV_ONE_US
            pinsel=(1 << 4) | 0,
            pinmode=0x03,
            shift_dir=1,
        )
    raise KeyError(f"unknown program {name!r}; available: {', '.join(available())}")


def available():
    return [
        "can-tx-host",
        "onewire-reset",
        "uart-tx-9600",
        "uart-tx-115200",
        "uart-rx-9600",
        "uart-rx-115200",
        "spi-mode0",
        "spi-mode1",
        "spi-mode2",
        "spi-mode3",
        "i2c-rw-100k",
        "smbus-write",
        "smbus-receive",
    ]


def build(name):
    """Assemble a registered program by name (`list` shows descriptions)."""
    return _build(name)


def load_on(host, program):
    """Load a Program onto a Pairlane host and enable+global-enable, bench order."""
    from .host import Pairlane

    assert isinstance(host, Pairlane)
    host.load_lane(
        program.lane,
        program.words,
        div=program.div,
        pinsel_=program.pinsel,
        pinmode=program.pinmode,
        shift_dir=program.shift_dir,
        gang=program.gang,
    )
    if program.gang and program.gang_pinsel is not None:
        host.configure_gang_lane3(program.gang_pinsel)
    for b in program.preload:
        host.push_tx(program.lane, b)
    host.set_global_enable(True)
    host.enable_lane(program.lane, shift_dir=program.shift_dir, gang=program.gang)
    return program
