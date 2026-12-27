"""Pad checker and RX waveform. Bits are counted in clk cycles.

Parity follows the public UART rule: the parity bit sits after D7 and
before the stop bit. Even parity makes the number of 1s in the eight data
bits plus the parity bit even. Odd parity makes that number odd.
"""

from cocotb.triggers import RisingEdge, ReadWrite, ClockCycles


def parity_bit(byte, kind):
    ones = (byte & 0xFF).bit_count()
    if kind == "even":
        return ones & 1
    if kind == "odd":
        return (ones & 1) ^ 1
    raise ValueError(kind)


def frame_bits(byte, stop=1, parity=None):
    bits = [0] + [((byte >> i) & 1) for i in range(8)]
    if parity is not None:
        bits.append(parity if parity in (0, 1) else parity_bit(byte, parity))
    bits.append(stop)
    return bits


def dirty_bit(value, n):
    """Outer quarters are the opposite of value. The middle stays value."""
    outer = n // 4
    mid = n - 2 * outer
    return [value ^ 1] * outer + [value] * mid + [value ^ 1] * outer


async def sample_tx(dut):
    await RisingEdge(dut.clk)
    await ReadWrite()
    oe = (int(dut.uio_oe.value) >> 0) & 1
    bit = (int(dut.uio_out.value) >> 0) & 1
    return oe, bit


async def capture_tx_frame(dut, n, nbytes=1, timeout_bits=40, nbits=10):
    """From the first driven falling edge, capture nbytes frames of nbits."""
    need = n * nbits * nbytes
    prev = 1
    for _ in range(timeout_bits * n):
        oe, bit = await sample_tx(dut)
        if prev == 1 and bit == 0 and oe == 1:
            samples = [(oe, bit)]
            for _ in range(need - 1):
                samples.append(await sample_tx(dut))
            return samples
        prev = bit if oe else 1
    raise AssertionError("TX start bit did not arrive")


def check_frames(samples, n, payload, stops=None, parity=None):
    if stops is None:
        stops = [1] * len(payload)
    expect = []
    for byte, stop in zip(payload, stops):
        expect += frame_bits(byte, stop, parity)
    assert len(samples) == n * len(expect), (len(samples), n, len(expect))
    for i, bit in enumerate(expect):
        chunk = samples[i * n:(i + 1) * n]
        oes = {oe for oe, _ in chunk}
        vals = {val for _, val in chunk}
        assert oes == {1}, (i, oes)
        assert vals == {bit}, (i, bit, vals)


def set_rx(dut, bit):
    cur = int(dut.uio_in.value)
    dut.uio_in.value = (cur & ~0x2) | ((bit & 1) << 1)


async def drive_level(dut, bit, clocks):
    set_rx(dut, bit)
    if clocks:
        await ClockCycles(dut.clk, clocks)


async def drive_frame(dut, byte, n, stop=1, dirty=False, arm=0, parity=None, flip_parity=False):
    await drive_level(dut, 1, arm)
    bits = frame_bits(byte, stop, parity)
    if flip_parity:
        bits[-2] ^= 1
    for i, bit in enumerate(bits):
        if dirty and 1 <= i <= 8:
            wave = dirty_bit(bit, n)
            for v in wave:
                await drive_level(dut, v, 1)
        else:
            await drive_level(dut, bit, n)


assert parity_bit(0x00, "even") == 0 and parity_bit(0x00, "odd") == 1
assert parity_bit(0x01, "even") == 1 and parity_bit(0x01, "odd") == 0
assert parity_bit(0xFF, "even") == 0 and parity_bit(0xFF, "odd") == 1
assert parity_bit(0x55, "even") == 0 and parity_bit(0x55, "odd") == 1
assert frame_bits(0x01) == [0, 1, 0, 0, 0, 0, 0, 0, 0, 1]
assert frame_bits(0x01, parity="even") == [0, 1, 0, 0, 0, 0, 0, 0, 0, 1, 1]
