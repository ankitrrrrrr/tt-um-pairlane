"""Driver unit tests: ISA encodings (SPEC 5/5.8 golden vectors), host
previous-word semantics against MockTransport, registry + CLI assembly.

Runs on plain python3 + pytest (no cocotb, no hardware). The one cross-check
against test/isa_util.py skips when cocotb is absent.
"""

import warnings

import pytest

from pairlane import isa
from pairlane.host import MockTransport, Pairlane, PairlaneError
from pairlane import programs


# --- ISA golden vectors (hand-computed from SPEC section 5) --------------------

def test_enc_layout():
    # SET a=100 (P/Q levels) b=3 -> opcode 100 <<13 | 100<<5 | 3
    assert isa.enc(isa.SET, a=0b100, b=3) == 0x8083
    # side-set + delay fields
    assert isa.enc(isa.OUT, a=1, b=1, delay=2, side=1, side_tgt=1) == (
        (0b011 << 13) | (1 << 12) | (1 << 11) | (2 << 8) | (1 << 5) | 1
    )


def test_mov_base_and_extensions():
    # legacy MOV X, OSR (ext=00) is bit-identical to pre-5.8 encoding
    assert isa.asm_mov(isa.MOV_DST_X, isa.MOV_SRC_OSR) == 0xA040
    # MOV Y, OSR matches the word smbus_prog emits at index 2 (0xa060)
    assert isa.asm_mov(isa.MOV_DST_Y, isa.MOV_SRC_OSR) == 0xA060
    # INC / XOR_P base sources
    assert isa.mov_inc(isa.MOV_DST_X) == 0xA045
    assert isa.mov_xor_p(isa.MOV_DST_X) == 0xA046
    assert isa.mov_zero(isa.MOV_DST_Y) == 0xA067
    # XOR_Q extension source (ext=01, src=100)
    assert isa.mov_xor_q(isa.MOV_DST_X) == 0xA04C
    # CRC reads: ext=01 src 000/001/010
    assert isa.asm_mov(isa.MOV_DST_X, isa.MOV_SRC_CRC_TOP8, ext=isa.EXT_EXT) == 0xA048
    assert isa.asm_mov(isa.MOV_DST_X, isa.MOV_SRC_CRC_BOT7, ext=isa.EXT_EXT) == 0xA049
    assert isa.asm_mov(isa.MOV_DST_X, isa.MOV_SRC_CRC_LO8, ext=isa.EXT_EXT) == 0xA04A
    # MOV-to-PC long jump: dst=101 ext=01 src=Y(011)
    assert isa.mov_to_pc(isa.MOV_SRC_Y) == 0xA0AB


def test_crc_ctl_encodings():
    # dst=111 -> 0xE0 base bits in field A; opcode MOV <<13 = 0xA000
    assert isa.crc_on() == 0xA0F0  # ext=10
    assert isa.crc_off() == 0xA0F8  # ext=11
    assert isa.crc_clear_and_on() == 0xA0E8  # ext=01
    assert isa.crc_ctl(mask=0, clear=True) == 0xA0E3  # ext=00 src=011 (clear, mask off)
    with pytest.raises(ValueError):
        isa.crc_ctl(mask=None)


def test_jmp_target_still_5_bits():
    assert isa.asm_jmp(isa.JMP_ALWAYS, 31) == 0x001F
    with pytest.raises(ValueError):
        isa.asm_jmp(isa.JMP_ALWAYS, 32)


def test_host_word_and_program_validation():
    assert isa.host_word(isa.SPI_WIMEM, 2, 63, 0xFFFF) == 0x323FFFFF
    assert isa.host_word(isa.SPI_READ, 0, 0x00, 0) == 0x20000000
    assert len(isa.validate_program([0] * 64)) == 64
    with pytest.raises(ValueError):
        isa.validate_program([0] * 65)
    with pytest.raises(ValueError):
        isa.validate_program([0x10000])


def test_crc8_pec():
    assert isa.crc8_smbus_pec(b"") == 0
    assert isa.crc8_smbus_pec(bytes([0x01])) == 0x07
    assert isa.crc8_smbus_pec(bytes([0xFF])) == 0xF3


def test_isa_util_crosscheck():
    pytest.importorskip("cocotb")
    import isa_util

    for dst in range(8):
        for src in range(8):
            for ext in range(4):
                assert isa.asm_mov(dst, src, ext=ext) == isa_util.asm_mov(dst, src, ext=ext)
    assert isa.mov_to_pc(isa.MOV_SRC_X) == isa_util.asm_mov_to_pc(isa_util.MOV_SRC_X)
    assert isa.crc_on() == isa_util.asm_crc_ctl(mask=1)
    assert isa.crc_off() == isa_util.asm_crc_ctl(mask=0)
    assert isa.crc_clear_and_on() == isa_util.asm_crc_ctl(mask=1, clear=True)
    assert isa_util.IMEM_WORDS == isa.IMEM_WORDS == 64


# --- Host driver against MockTransport -------------------------------------------

def make_host():
    transport = MockTransport()
    host = Pairlane(transport)
    host.begin()
    return host, transport


def test_read_id_previous_word_semantics():
    host, transport = make_host()
    assert host.verify_id() == 0x5031
    # traffic: READ ID word, then NOP word returning {00, addr, 0x5031}
    assert transport.transactions[0] == isa.host_word(isa.SPI_READ, 0, isa.REG_ID, 0)
    assert transport.transactions[1] == isa.host_word(isa.SPI_NOP, 0, 0, 0)
    host.end()


def test_read_reg_addr_echo_checked():
    class Garbage(MockTransport):
        def transfer_word(self, word):
            return super().transfer_word(word) | (0xAB << 16)  # corrupt addr echo

    host = Pairlane(Garbage())
    host.begin()
    with pytest.raises(PairlaneError):
        host.read_reg(0, isa.REG_ID)
    host.end()


def test_load_program_pads_to_64_and_rejects_overflow():
    host, transport = make_host()
    prog = [isa.enc(isa.SET, a=0b100, b=3), isa.asm_jmp(isa.JMP_ALWAYS, 0)]
    host.load_program(1, prog)
    assert transport.imem[1][:2] == prog
    assert transport.imem[1][2:] == [0] * 62
    wimem = [w for w in transport.transactions if (w >> 28) == isa.SPI_WIMEM]
    assert len(wimem) == 64
    with pytest.raises(ValueError):
        host.load_program(1, [0] * 65)
    host.end()


def test_lane_config_and_fifo_flow():
    host, transport = make_host()
    host.load_lane(0, [isa.asm_pull(block=True), isa.asm_push(block=True)], div=25,
                   pinsel_=isa.pinsel(0, 1), pinmode=0x03, shift_dir=1)
    host.push_tx(0, 0xA5)
    assert host.tx_count(0) == 1
    transport.queue_rx(0, [0x3C, 0xC3])
    assert host.rx_count(0) == 2
    assert host.pop_rx(0) == 0x3C
    assert host.pop_rx(0) == 0xC3
    assert host.rx_count(0) == 0
    host.enable_lane(0, shift_dir=1)
    host.set_global_enable(True)
    status = host.status()
    assert status & (1 << 4)  # lane0 enabled + global
    host.end()


def test_sck_cap_warning():
    with warnings.catch_warnings(record=True) as caught:
        warnings.simplefilter("always")
        Pairlane(MockTransport(sck_hz=3_000_000))
    assert any(issubclass(w.category, UserWarning) and "2" in str(w.message) for w in caught)
    with warnings.catch_warnings(record=True) as caught:
        warnings.simplefilter("always")
        Pairlane(MockTransport())  # default 1 MHz: quiet
    assert not caught


def test_no_role_in_public_api():
    host, _ = make_host()
    assert not hasattr(host, "set_role")
    assert not hasattr(isa, "REG_ROLE")
    assert not hasattr(isa, "REG_ROLEMAP") or isa.REG_ROLEMAP == 0x03  # read-only map only


# --- Registry / CLI ----------------------------------------------------------------

def test_registry_builds_all_programs():
    for name in programs.available():
        prog = programs.build(name)
        assert prog.words, name
        assert len(prog.words) <= 64, name
        assert all(0 <= w <= 0xFFFF for w in prog.words), name
    spi = programs.build("spi-mode0")
    assert spi.gang and spi.lane == 2 and spi.gang_pinsel is not None
    assert programs.build("uart-rx-9600").preload == [46]
    with pytest.raises(KeyError):
        programs.build("can-tx")  # CAN-as-program bench not landed; must not fake it


def test_cli_assemble_and_load_mock(capsys):
    from pairlane.cli import main

    assert main(["assemble", "uart-tx-9600", "--format", "words"]) == 0
    out = capsys.readouterr().out.split()
    assert len(out) == len(programs.build("uart-tx-9600").words)
    assert main(["load", "spi-mode3", "--mock"]) == 0
    loaded = capsys.readouterr().out
    assert loaded.splitlines()[0].startswith("# spi-mode3:")
    assert "host words (mock)" in loaded.splitlines()[0]
    assert main(["id", "--mock"]) == 0
    assert "0x5031" in capsys.readouterr().out


def test_serial_bridge_transport_framing(monkeypatch):
    serial = pytest.importorskip("serial")
    from pairlane.host import SerialBridgeTransport

    class FakeSerial:
        def __init__(self):
            self.written = []
            self.replies = [b"00000000\n", b"00005031\n"]

        def write(self, data):
            self.written.append(data)

        def flush(self):
            pass

        def readline(self):
            return self.replies.pop(0)

        def close(self):
            pass

    fake = FakeSerial()
    monkeypatch.setattr(serial, "Serial", lambda *a, **k: fake)
    t = SerialBridgeTransport("/dev/fake0")
    t.begin()
    assert t.transfer_word(0x20000000) == 0
    assert t.transfer_word(0x00000000) == 0x5031
    t.end()
    assert fake.written == [b"CS0\n", b"20000000\n", b"00000000\n", b"CS1\n"]


def test_assemble_module_smbus_without_hardware():
    words = programs.assemble_module("verif/smbus/prog/smbus_prog.py", "smbus_write_program")
    assert len(words) == 32
    assert words[0] == 0x8083  # SET P=1,Q=1 (smbus_prog word 0)


def test_host_encoded_can_and_presence():
    from pairlane.can_tx import transmit
    tx = programs.build("can-tx-host")
    assert tx.words == transmit(0x123) and tx.div == 30 and tx.pinsel == 0x10
    with pytest.raises(ValueError):
        transmit(0x123, b"\x55" * 8)  # alternating data exceeds instruction budget
    reset = programs.build("onewire-reset")
    assert reset.pinmode == 1 and reset.div == 300 and len(reset.words) == 30


def test_spidev_read_and_nop_share_chip_select(monkeypatch):
    """Every xfer2 starts with a fresh CS, clearing the previous result."""
    import sys
    from types import SimpleNamespace
    from pairlane.host import SpiDevTransport

    calls = []

    def transaction(tx):
        calls.append(bytes(tx))
        # The first 32 bits in each transaction always read zero.
        if len(tx) == 4:
            return [0] * 4
        assert len(tx) == 8 and tx[4:] == [0] * 4
        addr = tx[1]
        return [0] * 4 + [0, addr, 0x50, 0x31]

    dev = SimpleNamespace(open=lambda bus, dev: None, xfer2=transaction)
    monkeypatch.setitem(sys.modules, "spidev", SimpleNamespace(SpiDev=lambda: dev))
    with Pairlane(SpiDevTransport()) as host:
        assert host.verify_id() == 0x5031
        assert host.read_reg(2, 0x11) == 0x5031
        host.write_reg(2, 0x11, 0x1234)
    assert calls == [bytes.fromhex(frame) for frame in (
        "2000000000000000", "2211000000000000", "12111234")]
