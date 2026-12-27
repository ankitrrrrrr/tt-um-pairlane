"""Host SPI mode 0, spec section 3.

SCK ui_in[0], MOSI ui_in[1], CS_n ui_in[2], MISO uo_out[0].
Words are 32 bits, MSB first. MISO during a word is the previous word's
result. The first word after CS_n falls is 0.
"""

from cocotb.triggers import ClockCycles, RisingEdge, ReadOnly

NOP = 0x0
WRITE = 0x1
READ = 0x2
WIMEM = 0x3


class Host:
    def __init__(self, dut):
        self.dut = dut

    def _pack_ui(self, sck, mosi, cs):
        self.dut.ui_in.value = (cs << 2) | (mosi << 1) | sck

    async def idle(self):
        self._pack_ui(0, 0, 1)
        await ClockCycles(self.dut.clk, 2)

    async def _xfer(self, word):
        """CS is already low. Returns the 32-bit MISO word."""
        miso = 0
        for i in range(32):
            self._pack_ui(0, (word >> (31 - i)) & 1, 0)
            await ClockCycles(self.dut.clk, 2)
            self._pack_ui(1, (word >> (31 - i)) & 1, 0)
            await RisingEdge(self.dut.clk)
            await ReadOnly()
            miso = ((miso << 1) | (int(self.dut.uo_out.value) & 1)) & 0xFFFFFFFF
            await ClockCycles(self.dut.clk, 1)
            self._pack_ui(0, (word >> (31 - i)) & 1, 0)
            await ClockCycles(self.dut.clk, 2)
        return miso

    async def begin(self):
        await self.idle()
        self._pack_ui(0, 0, 0)
        await ClockCycles(self.dut.clk, 3)

    async def end(self):
        await self.idle()

    def _cmd(self, op, lane, addr, data):
        return ((op & 0xF) << 28) | ((lane & 0xF) << 24) | ((addr & 0xFF) << 16) | (data & 0xFFFF)

    async def write(self, lane, addr, data, op=WRITE):
        await self._xfer(self._cmd(op, lane, addr, data))

    async def read(self, lane, addr):
        await self._xfer(self._cmd(READ, lane, addr, 0))
        miso = await self._xfer(self._cmd(NOP, 0, 0, 0))
        return miso & 0xFFFF

    async def write_imem(self, lane, program):
        assert len(program) <= 64
        for i, word in enumerate(program):
            await self.write(lane, i, word, op=WIMEM)
        for i in range(len(program), 64):
            await self.write(lane, i, 0, op=WIMEM)

    async def push_tx(self, lane, byte):
        await self.write(lane, 0x15, byte & 0xFF)

    async def rx_count(self, lane):
        fstat = await self.read(lane, 0x17)
        return (fstat >> 4) & 0xF

    async def pop_rx(self, lane):
        return (await self.read(lane, 0x16)) & 0xFF
