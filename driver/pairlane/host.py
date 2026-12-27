"""Host driver for the pair-lane protocol engine (docs/SPEC.md section 3/4).

The chip is loaded over a dedicated SPI-mode-0 host port that is *async* to
the 60 MHz lane clock: ``host_spi.v`` passes SCK/MOSI/CS_n through two-flop
synchronizers, so SCK half-periods must span several lane clocks. Hard cap
for initial bring-up: **SCK <= 2 MHz at 60 MHz clk** (the cocotb benches hold
each SCK half-cycle for ~6 clk); the driver defaults to 1 MHz and warns above
the cap. Sample MISO in mode 0 — it changes on the synchronized falling SCK
edge after a completed word, and a word's MISO carries the *previous* word's
result. Reads therefore transfer a READ word followed by a NOP word.

No ROLE/ROLEMAP helpers are exposed (ROLE is a no-effect host label; see
``isa.py``). Generic register access remains available via write_reg/read_reg.
"""

import warnings
from collections import deque

from . import isa

DEFAULT_SCK_HZ = 1_000_000
MAX_SCK_HZ_INITIAL = 2_000_000  # raise only after measuring against the 60 MHz clk

__all__ = [
    "DEFAULT_SCK_HZ",
    "MAX_SCK_HZ_INITIAL",
    "PairlaneError",
    "Transport",
    "SpiDevTransport",
    "SerialBridgeTransport",
    "MockTransport",
    "Pairlane",
]


class PairlaneError(RuntimeError):
    pass


class Transport:
    """Byte-level host transport: CS framing plus 32-bit mode-0 transfers.

    Implementations: `SpiDevTransport` (Linux spidev, direct wiring),
    `SerialBridgeTransport` (USB serial to a Pico-class bridge firmware), and
    `MockTransport` (in-memory SPEC model for dry runs and tests).
    """

    sck_hz = DEFAULT_SCK_HZ

    def begin(self):
        raise NotImplementedError

    def end(self):
        raise NotImplementedError

    def transfer_word(self, word):
        raise NotImplementedError

    def close(self):
        pass

    def dft_set_pins(self, capture=0, shift_en=0, scan_in=0, apply=0, strap=0):
        """Drive the DFT debug-scan pins (SPEC section 10), levels only.

        Implementations must hold each level for at least one DUT clk with
        setup/hold met (bridge firmware owns this timing). Raises
        NotImplementedError when the wiring/bridge exposes no DFT pins.
        """
        raise NotImplementedError

    def __enter__(self):
        self.begin()
        return self

    def __exit__(self, *exc):
        self.end()
        return False


class SpiDevTransport(Transport):
    """Direct SPI master via Linux spidev (e.g. /dev/spidev0.0 on the host MCU/board)."""

    def __init__(self, device="/dev/spidev0.0", sck_hz=DEFAULT_SCK_HZ):
        try:
            import spidev
        except ImportError as e:  # pragma: no cover - hardware path
            raise PairlaneError("spidev is not available; use SerialBridgeTransport or MockTransport") from e
        self.sck_hz = sck_hz
        self._spi = spidev.SpiDev()
        import re

        m = re.search(r"spidev(\d+)\.(\d+)$", device)
        bus, dev = (int(m.group(1)), int(m.group(2))) if m else (0, 0)
        self._spi.open(bus, dev)
        self._spi.mode = 0
        self._spi.max_speed_hz = sck_hz
        self._spi.no_cs = False

    def begin(self):
        pass  # spidev asserts CS per transfer; framing is one word per transfer here

    def end(self):
        pass

    def transfer_word(self, word):  # pragma: no cover - hardware path
        data = int(word).to_bytes(4, "big")
        out = self._spi.xfer2(data)
        return int.from_bytes(bytes(out), "big")

    def close(self):  # pragma: no cover - hardware path
        self._spi.close()


class SerialBridgeTransport(Transport):
    """USB-serial transport to a bridge firmware (Pico-class host, future work).

    Bridge protocol (driver-defined; firmware must implement it): CS is held
    low for a session between ``begin``/``end``. Each host word is sent as one
    line of 8 uppercase hex digits + ``\\n``; the bridge replies with one line
    of 8 hex digits (the MISO word) + ``\\n``. ``begin``/``end`` lines are
    ``CS0``/``CS1`` with no reply.
    """

    def __init__(self, port, baudrate=115200, sck_hz=DEFAULT_SCK_HZ, timeout=2.0):
        try:
            import serial
        except ImportError as e:
            raise PairlaneError("pyserial is not installed; pip install -r driver/requirements.txt") from e
        self.sck_hz = sck_hz
        self._ser = serial.Serial(port, baudrate=baudrate, timeout=timeout)

    def begin(self):
        self._ser.write(b"CS0\n")
        self._ser.flush()

    def end(self):
        self._ser.write(b"CS1\n")
        self._ser.flush()

    def transfer_word(self, word):  # pragma: no cover - hardware path
        self._ser.write(f"{word & 0xFFFFFFFF:08X}\n".encode("ascii"))
        self._ser.flush()
        line = self._ser.readline().decode("ascii", "replace").strip()
        try:
            return int(line, 16)
        except ValueError as e:
            raise PairlaneError(f"bridge reply not hex32: {line!r}") from e

    def close(self):  # pragma: no cover - hardware path
        self._ser.close()


class MockTransport(Transport):
    """In-memory SPEC section 3/4 model: previous-word MISO, per-lane regs/imem/FIFOs.

    Records every transferred word in ``transactions`` so examples and tests
    can assert the exact host traffic a program produces. ``queue_rx`` preloads
    bytes a lane program is assumed to have received.
    """

    def __init__(self, sck_hz=DEFAULT_SCK_HZ):
        self.sck_hz = sck_hz
        self.transactions = []
        self._prev = 0
        self.regs = {lane: {} for lane in range(4)}
        self.globals = {}
        self.imem = {lane: [0] * isa.IMEM_WORDS for lane in range(4)}
        self.tx_fifo = {lane: [] for lane in range(4)}
        self.rx_fifo = {lane: deque() for lane in range(4)}
        self.tx_overflow = {lane: False for lane in range(4)}
        self.rx_underflow = {lane: False for lane in range(4)}
        self.dft_pins = {"capture": 0, "shift_en": 0, "scan_in": 0, "apply": 0, "strap": 0}
        self.dft_pin_log = []

    def dft_set_pins(self, capture=0, shift_en=0, scan_in=0, apply=0, strap=0):
        # Records pin levels only; the mock does not simulate DFT state.
        self.dft_pins = {
            "capture": capture & 1,
            "shift_en": shift_en & 1,
            "scan_in": scan_in & 1,
            "apply": apply & 1,
            "strap": strap & 1,
        }
        self.dft_pin_log.append(dict(self.dft_pins))

    def begin(self):
        self._prev = 0  # first word after CS falls returns 0 (SPEC section 3)

    def end(self):
        pass

    def queue_rx(self, lane, data):
        for b in data:
            self.rx_fifo[lane].append(b & 0xFF)

    def _read_val(self, lane, addr):
        if addr == isa.REG_ID:
            return isa.DEVICE_ID
        if addr == isa.REG_CTRL:
            return self.globals.get(addr, 0)
        if addr == isa.REG_STATUS:
            val = 0
            for ln in range(4):
                if self.regs[ln].get(isa.REG_LCTRL, 0) & 1 and self.globals.get(isa.REG_CTRL, 0) & 1:
                    val |= 1 << (4 + ln)
                if self.tx_fifo[ln]:
                    val |= 1 << (8 + ln)
                if self.rx_fifo[ln]:
                    val |= 1 << (12 + ln)
            return val
        if addr == isa.REG_TX:
            return len(self.tx_fifo[lane]) & 0xF
        if addr == isa.REG_RX:
            if self.rx_fifo[lane]:
                return self.rx_fifo[lane].popleft()
            self.rx_underflow[lane] = True
            return 0
        if addr == isa.REG_FSTAT:
            f = self.regs[lane].copy()
            val = (len(self.tx_fifo[lane]) & 0xF) | ((len(self.rx_fifo[lane]) & 0xF) << 4)
            val |= (1 << 8) if self.tx_overflow[lane] else 0
            val |= (1 << 9) if self.rx_underflow[lane] else 0
            val |= (1 << 10) if len(self.tx_fifo[lane]) >= 4 else 0
            val |= (1 << 11) if not self.rx_fifo[lane] else 0
            return val
        return self.regs[lane].get(addr, f.get(addr, 0))

    def transfer_word(self, word):
        word &= 0xFFFFFFFF
        self.transactions.append(word)
        result = self._prev
        op, lane, addr, data = (word >> 28) & 0xF, (word >> 24) & 0xF, (word >> 16) & 0xFF, word & 0xFFFF
        new = 0
        if op == isa.SPI_WRITE:
            if addr >= 0x10:
                enabled = self.regs[lane].get(isa.REG_LCTRL, 0) & 1
                if addr == isa.REG_LCTRL or not enabled:  # SPEC section 2 ignore rule
                    if addr == isa.REG_TX:
                        if len(self.tx_fifo[lane]) >= 4:
                            self.tx_overflow[lane] = True
                        else:
                            self.tx_fifo[lane].append(data & 0xFF)
                    elif addr == isa.REG_FSTAT:
                        if data & (1 << 8):
                            self.tx_overflow[lane] = False
                        if data & (1 << 9):
                            self.rx_underflow[lane] = False
                    self.regs[lane][addr] = data
            else:
                self.globals[addr] = data
        elif op == isa.SPI_READ:
            new = (addr << 16) | self._read_val(lane, addr)
        elif op == isa.SPI_WIMEM:
            enabled = self.regs[lane].get(isa.REG_LCTRL, 0) & 1
            if not enabled and addr < isa.IMEM_WORDS:
                self.imem[lane][addr] = data
        self._prev = new
        return result

    def close(self):
        pass


class Pairlane:
    """SPEC section 3 host driver over any `Transport`."""

    def __init__(self, transport, sck_hz=None):
        self.transport = transport
        hz = transport.sck_hz if sck_hz is None else sck_hz
        if hz > MAX_SCK_HZ_INITIAL:
            warnings.warn(
                f"host SCK {hz} Hz exceeds the {MAX_SCK_HZ_INITIAL} Hz initial cap "
                "(host_spi.v synchronizers need several 60 MHz clk per SCK half-cycle); "
                "raise only after measuring SCK setup against clk",
                UserWarning,
                stacklevel=2,
            )
        self.sck_hz = hz

    # -- framing ---------------------------------------------------------------
    def begin(self):
        self.transport.begin()
        return self

    def end(self):
        self.transport.end()

    def close(self):
        self.transport.close()

    def __enter__(self):
        return self.begin()

    def __exit__(self, *exc):
        self.end()
        return False

    # -- raw words ---------------------------------------------------------------
    def _transfer(self, word):
        return self.transport.transfer_word(word) & 0xFFFFFFFF

    def nop(self, lane=0, addr=0, data=0):
        return self._transfer(isa.host_word(isa.SPI_NOP, lane, addr, data))

    def write_reg(self, lane, addr, data):
        return self._transfer(isa.host_word(isa.SPI_WRITE, lane, addr, data))

    def read_reg(self, lane, addr):
        """Previous-word semantics: READ word, then NOP returns {00, addr, rdata}."""
        self._transfer(isa.host_word(isa.SPI_READ, lane, addr, 0))
        res = self._transfer(isa.host_word(isa.SPI_NOP, 0, 0, 0))
        if (res >> 24) & 0xFF:
            raise PairlaneError(f"READ result byte [31:24] non-zero: {res:#010x}")
        if ((res >> 16) & 0xFF) != (addr & 0xFF):
            raise PairlaneError(f"READ addr echo mismatch: got {(res >> 16) & 0xFF:#x}, exp {addr & 0xFF:#x}")
        return res & 0xFFFF

    # -- device-level ------------------------------------------------------------
    def read_id(self):
        return self.read_reg(0, isa.REG_ID)

    def verify_id(self):
        dev_id = self.read_id()
        if dev_id != isa.DEVICE_ID:
            raise PairlaneError(f"ID mismatch: got {dev_id:#06x}, exp {isa.DEVICE_ID:#06x} (0x5031)")
        return dev_id

    def set_global_enable(self, on):
        return self.write_reg(0, isa.REG_CTRL, 1 if on else 0)

    def status(self):
        return self.read_reg(0, isa.REG_STATUS)

    # -- lane loading --------------------------------------------------------------
    def load_program(self, lane, words, pad_zero=True):
        words = isa.validate_program(words)
        for i, w in enumerate(words):
            self._transfer(isa.host_word(isa.SPI_WIMEM, lane, i, w))
        if pad_zero:
            for i in range(len(words), isa.IMEM_WORDS):
                self._transfer(isa.host_word(isa.SPI_WIMEM, lane, i, 0))

    def configure_lane(self, lane, div=1, pinsel_=0, pinmode=0, shift_dir=0, gang=False, pc=0):
        """Write lane CSRs with the lane left disabled; call load_program first or after."""
        self.write_reg(lane, isa.REG_LCTRL, 0)
        self.write_reg(lane, isa.REG_DIV, div)
        self.write_reg(lane, isa.REG_PINSEL, pinsel_)
        self.write_reg(lane, isa.REG_PINMODE, pinmode)
        self.write_reg(lane, isa.REG_PC, pc)
        self.write_reg(lane, isa.REG_LCTRL, ((shift_dir & 1) << 2) | ((1 if gang else 0) << 1))

    def configure_gang_lane3(self, pinsel_, pinmode=0, pc=0):
        """Map lane 3 pads for use as lane 2's R/S (SPEC section 6); lane 3 stays disabled."""
        self.write_reg(3, isa.REG_LCTRL, 0)
        self.write_reg(3, isa.REG_PINSEL, pinsel_)
        self.write_reg(3, isa.REG_PINMODE, pinmode)
        self.write_reg(3, isa.REG_PC, pc)

    def load_lane(self, lane, words, div=1, pinsel_=0, pinmode=0, shift_dir=0, gang=False, pc=0):
        self.write_reg(lane, isa.REG_LCTRL, 0)
        self.load_program(lane, words)
        self.configure_lane(lane, div=div, pinsel_=pinsel_, pinmode=pinmode, shift_dir=shift_dir, gang=gang, pc=pc)

    def enable_lane(self, lane, shift_dir=0, gang=False):
        self.write_reg(lane, isa.REG_LCTRL, 1 | ((shift_dir & 1) << 2) | ((1 if gang else 0) << 1))

    def disable_lane(self, lane, shift_dir=0, gang=False):
        self.write_reg(lane, isa.REG_LCTRL, ((shift_dir & 1) << 2) | ((1 if gang else 0) << 1))

    # -- FIFOs ---------------------------------------------------------------------
    def push_tx(self, lane, byte):
        return self.write_reg(lane, isa.REG_TX, byte & 0xFF)

    def tx_count(self, lane):
        return self.read_reg(lane, isa.REG_TX) & 0xF

    def pop_rx(self, lane):
        return self.read_reg(lane, isa.REG_RX) & 0xFF

    def rx_count(self, lane):
        return (self.read_reg(lane, isa.REG_FSTAT) >> 4) & 0xF

    def fstat(self, lane):
        return self.read_reg(lane, isa.REG_FSTAT)

    def clear_sticky(self, lane):
        return self.write_reg(lane, isa.REG_FSTAT, (1 << 8) | (1 << 9))

    # -- DFT debug scan (SPEC section 10) ----------------------------------------
    # Requires a transport with DFT pin control (Pico bridge firmware or
    # direct GPIO wiring); the strap must stay 0 in normal operation and is
    # only ever asserted through these methods.

    DFT_CHAIN_W = 560  # generated bit map: docs/dft_chain_map.md

    def _dft_pins(self, **kw):
        try:
            self.transport.dft_set_pins(**kw)
        except NotImplementedError as e:
            raise PairlaneError(
                "transport has no DFT pin control: expose ui[3:7]/uo[1] "
                "(SPEC section 10) in the bridge firmware or wiring"
            ) from e

    def dft_set_strap(self, on, capture=0, shift_en=0, scan_in=0, apply=0):
        self._dft_strap = 1 if on else 0
        self._dft_pins(
            capture=capture, shift_en=shift_en, scan_in=scan_in,
            apply=apply, strap=self._dft_strap,
        )

    def dft_capture(self):
        """Pulse CAPTURE for one held level (transport owns clk timing)."""
        strap = getattr(self, "_dft_strap", 0)
        self._dft_pins(capture=1, strap=strap)
        self._dft_pins(capture=0, strap=strap)

    def dft_shift_bit(self, scan_in, read_scan_out):
        """One shift step: read SCAN_OUT via read_scan_out(), then shift."""
        strap = getattr(self, "_dft_strap", 0)
        bit = read_scan_out() & 1
        self._dft_pins(shift_en=1, scan_in=scan_in & 1, strap=strap)
        self._dft_pins(shift_en=0, scan_in=scan_in & 1, strap=strap)
        return bit

    def dft_shift_out(self, read_scan_out, width=None):
        """Shift the whole chain out MSB-first; returns the chain integer."""
        width = self.DFT_CHAIN_W if width is None else width
        value = 0
        for _ in range(width):
            value = (value << 1) | self.dft_shift_bit(0, read_scan_out)
        return value

    def dft_shift_in(self, value, width=None):
        """Shift a full chain value in (MSB first); bit-exact after width shifts."""
        width = self.DFT_CHAIN_W if width is None else width
        strap = getattr(self, "_dft_strap", 0)
        for i in range(width):
            bit = (value >> (width - 1 - i)) & 1
            self._dft_pins(shift_en=1, scan_in=bit, strap=strap)
            self._dft_pins(shift_en=0, scan_in=bit, strap=strap)

    def dft_apply(self):
        """Pulse APPLY. RTL refuses it while any lane/global enable is set."""
        strap = getattr(self, "_dft_strap", 0)
        self._dft_pins(apply=1, strap=strap)
        self._dft_pins(apply=0, strap=strap)
