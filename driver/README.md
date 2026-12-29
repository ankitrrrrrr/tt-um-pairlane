# Pairlane host driver + assembler

Software side of the protocol-emulator ASIC: a standalone Python driver for
the SPEC §3 host port and a unified assembler over the bench-verified lane
programs in `verif/*_prog.py`. The same program words and host transactions
run under cocotb (RTL), on the FPGA bench, and on silicon — one program
source for every target. Behavioural contract: `../docs/SPEC.md` (this
driver implements §3 host words and §4 registers, and encodes §5 ISA).

## Quick start

```sh
python3 -m venv ../.venv
../.venv/bin/python -m pip install -r ../requirements-dev.txt
../.venv/bin/python -m pytest tests -q           # driver unit tests (no hardware)
PYTHONPATH=. python3 -m pairlane list         # registered programs + configs
PYTHONPATH=. python3 -m pairlane load uart-tx-115200 --mock   # dry-run load trace
```

Examples (dry-run by default, `--mock`; add `--serial PORT` or `--spidev DEV`
for hardware):

```sh
python3 examples/uart_tx.py --baud 115200 --data 55AA
python3 examples/spi_master.py --mode 3 --mosi A5
python3 examples/i2c_master.py
python3 examples/smbus_master.py --op write
```

## API sketch

```python
from pairlane import Pairlane, SerialBridgeTransport, programs

host = Pairlane(SerialBridgeTransport("/dev/ttyACM0"))
host.begin()
host.verify_id()                              # expects 0x5031
prog = programs.build("uart-tx-115200")       # words + lane config from verif/uart
programs.load_on(host, prog)                  # imem + CSRs + preload + enable
print(host.status())
host.end()
```

`pairlane.isa` is the pure assembler (`enc`, `asm_*`, MOV §5.8 extensions:
INC/XOR_P/XOR_Q, CRC reads/`crc_on|off|clear_and_on`, `mov_to_pc` long jump
to imem words 32–63, `crc8_smbus_pec` for host-side PEC). `programs.build(name)`
returns a `Program` (words, lane, div, pinsel, pinmode, shift_dir, gang,
preload). The registered `can-tx-host` example sends ID 0x123 using a
host-encoded frame and samples ACK. `can_tx.transmit(id, data)` rejects
frames that exceed 64 instructions. It requires an empty TX FIFO and fresh
ISR, as does the `onewire-reset` presence sampler. Use a fresh reset for
either example. The MSB of the RX result is zero for a dominant ACK or
presence and one for a missing response.

There is **no ROLE API**: ROLE (SPEC §4, 0x18) is a no-effect host label
(deferred removal decision), so the driver exposes neither a setter nor a
constant for it. Generic `write_reg/read_reg` remain for bench parity.

## Host-port rules the driver enforces/documents

- **Previous-word MISO (SPEC §3).** A word's MISO returns the *previous*
  word's result; the first word after CS falls returns 0. `read_reg` sends
  READ then a NOP and validates the `{00, addr, rdata}` echo.
- **SCK cap.** `host_spi.v` synchronizes SCK/MOSI/CS_n through two flops, so
  each SCK half-period must span several 60 MHz lane clocks (benches hold
  ~6 clk). Driver default **1 MHz**, hard initial cap **2 MHz** (warns above;
  raise only after measuring SCK setup against clk). Sample MISO mode 0.
- **Load order (SPEC §2).** Imem/CSR writes and TX-FIFO pushes are accepted
  only while the lane is disabled; RX pop reads work any time. `load_on`
  preloads TX bytes before enabling — streaming more than the 4-deep FIFO
  mid-frame requires a bench-style stall/feed loop (see `verif/smbus`).
- **Wiring (host side).** `ui_in[0]=SCK, [1]=MOSI, [2]=CS_n` (idle high),
  `uo_out[0]=MISO`; all eight `uio` pads stay free for lane protocols.
  Open-drain pads (I2C/SMBus/1-Wire) need **external pull-ups** and a common
  GND with the DUT board; pads are 3.3 V logic. The shared board pin table
  (FPGA header ↔ signal ↔ host GPIO) lives with the FPGA workstream; this
  driver only assumes the four host wires above.

## Transports

- `SpiDevTransport("/dev/spidev0.0")` — direct Linux SPI master (mode 0). READ and NOP share one eight-byte transfer to keep chip select low.
- `SerialBridgeTransport("/dev/ttyACM0")` — USB-serial to a Pico-class bridge
  (see the [bridge implementation](../fpga/pico_bridge.py) and [mock tests](tests/test_bridge.py): `CS0`/`CS1`
  lines frame a session, each host word is one line of 8 hex digits, reply
  is the 8-digit MISO word).
- `MockTransport` — in-memory SPEC §3/§4 model with previous-word semantics
  and a transaction log; used by examples (default) and unit tests.

Deps: `requirements.txt` (pyserial). Everything else is stdlib; assembling
programs needs no cocotb (the SMBus builder falls back to local encodings).
