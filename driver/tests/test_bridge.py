"""Host-side test of the MicroPython bridge with a fake SPI peripheral."""
import io

import pytest

from fpga.pico_bridge import serve


class Pins:
    def __init__(self):
        self.levels = []
        self.words = []

    def value(self, level):
        self.levels.append(level)

    def write_readinto(self, tx, rx):
        assert self.levels[-1] == 0
        self.words.append(tx.hex())
        rx[:] = bytes.fromhex("00005031") if len(self.words) == 2 else bytes(4)


def test_bridge_one_cs_window():
    fake = Pins()
    sink = io.StringIO()
    serve(fake, fake, io.StringIO("CS0\n20000000\n00000000\nCS1\n"), sink)
    assert fake.words == ["20000000", "00000000"]
    assert fake.levels == [1, 0, 1, 1]
    assert sink.getvalue() == "00000000\n00005031\n"


def test_bridge_bad_word_deselects():
    fake = Pins()
    sink = io.StringIO()
    serve(fake, fake, io.StringIO("CS0\nNOTHEX!!\n00000000\n"), sink)
    assert not fake.words and fake.levels[-1] == 1
    assert sink.getvalue() == "ERR\nERR\n"


def test_bridge_bus_error_releases_cs():
    fake = Pins()

    def fail(tx, rx):
        raise OSError("fake SPI error")

    fake.write_readinto = fail
    with pytest.raises(OSError):
        serve(fake, fake, io.StringIO("CS0\n20000000\n"), io.StringIO())
    assert fake.levels[-1] == 1
