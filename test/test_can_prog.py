"""Decode the production lane TXD waveform and supply a simulated ACK."""
import cocotb
from cocotb.triggers import ClockCycles, ReadOnly, with_timeout
from bench_common import enable_lane, load_lane, open_host, reset, start_clock
from can_codec import LOCK_VEC1_STUFFED_STR, unpack_frame
from pairlane.can_tx import transmit


async def send(dut, identifier, payload, ack):
    start_clock(dut)
    await reset(dut, uio_in=2)
    host = await open_host(dut)
    await load_lane(host, 0, transmit(identifier, payload), 30, 0x10)
    await host.write(0, 1, 1)
    await enable_lane(host, 0)
    await host.end()
    await with_timeout(dut.uio_oe.value_change, 2, "us")
    assert int(dut.uio_out.value) == 1
    await with_timeout(dut.uio_out.value_change, 6, "us")
    # Locate ACK by destuffing the sampled TX waveform. Do not consult
    # the encoder's bit indices or the DUT's program counter.
    bits = []
    run = count = 0
    prev = None
    crc_done = False
    trailer = 0
    for _ in range(150):
        if crc_done:
            trailer += 1
            if trailer == 2 and ack:
                dut.uio_in.value = 0
            elif trailer == 3:
                dut.uio_in.value = 2
        await ClockCycles(dut.clk, 30)
        await ReadOnly()
        bit = int(dut.uio_out.value)
        assert int(dut.uio_oe.value) == 1 and bit in (0, 1)
        bits.append(bit)
        if crc_done:
            assert bit == 1
            if trailer == 10:
                break
        else:
            if run == 5:
                assert bit != prev
            else:
                count += 1
            run = run + 1 if bit == prev else 1
            prev = bit
            crc_done = count == 34 + 8 * len(payload) and run != 5
        await ClockCycles(dut.clk, 30)
    assert trailer == 10
    if identifier == 0x123 and not payload:
        assert ''.join(map(str, bits[:-10])) == LOCK_VEC1_STUFFED_STR
    frame = unpack_frame(bits)
    assert frame.ok, frame.errors
    assert (frame.frame_id, frame.data) == (identifier, payload)
    await ClockCycles(dut.clk, 120)
    await host.begin()
    assert await host.rx_count(0) == 1
    assert await host.pop_rx(0) == (0 if ack else 0x80)
    await host.end()


@cocotb.test()
async def acked_lock_vector(dut):
    await send(dut, 0x123, b"", True)


@cocotb.test()
async def missing_ack(dut):
    await send(dut, 0, bytes([0, 0xff, 0x55]), False)
