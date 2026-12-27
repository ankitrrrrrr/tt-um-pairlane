"""Pure CAN 2.0A standard data frame codec: CRC-15, stuffing, unstuffing, pack, unpack.

Framework-independent. Covers standard data frames only (11-bit ID, DLC 0..8).
"""

from dataclasses import dataclass
from typing import Iterable, List, Optional, Sequence, Tuple

CRC15_POLY = 0x4599
INTERFRAME_IDLE_BITS = 3

# Lock vectors from specification:
# 1) ID 0x123, DLC 0: CRC 0x6858, one stuff bit.
LOCK_VEC1_ID = 0x123
LOCK_VEC1_DLC = 0
LOCK_VEC1_CRC = 0x6858
LOCK_VEC1_STUFFED_STR = "000100100011" "00000" "1" "00" "110100001011000"

# 2) ID 0x000, DLC 0: CRC 0x0000.
LOCK_VEC2_ID = 0x000
LOCK_VEC2_DLC = 0
LOCK_VEC2_CRC = 0x0000


class CanCodecError(ValueError):
    """Raised when frame packing, unstuffing, CRC, or field checks fail."""


@dataclass(frozen=True)
class DecodedCanFrame:
    frame_id: int
    rtr: int
    ide: int
    r0: int
    dlc: int
    data: bytes
    crc: int
    computed_crc: int
    crc_delim: int
    ack_slot: int
    ack_delim: int
    eof: Tuple[int, ...]
    stuff_count: int
    stuffed_sof_to_crc_bits: Tuple[int, ...]
    destuffed_sof_to_crc_bits: Tuple[int, ...]
    errors: Tuple[str, ...]

    @property
    def ok(self) -> bool:
        return len(self.errors) == 0


@dataclass(frozen=True)
class EncodedCanFrame:
    frame_id: int
    dlc: int
    data: bytes
    crc: int
    destuffed_sof_to_data: Tuple[int, ...]
    destuffed_sof_to_crc: Tuple[int, ...]
    stuffed_sof_to_crc: Tuple[int, ...]
    wire_bits: Tuple[int, ...]
    ack_bit_index: int
    stuff_count: int


def int_to_bits(value: int, width: int) -> List[int]:
    """Convert unsigned integer to `width` MSB-first bits."""
    return [(value >> shift) & 1 for shift in range(width - 1, -1, -1)]


def bits_to_int(bits: Sequence[int]) -> int:
    """Convert MSB-first sequence of 0/1 bits into an unsigned integer."""
    out = 0
    for bit in bits:
        out = (out << 1) | (bit & 1)
    return out


def crc15(destuffed_bits: Iterable[int]) -> int:
    """CAN CRC-15 (poly 0x4599, init 0) over destuffed SOF through data bits."""
    crc = 0
    for raw_bit in destuffed_bits:
        bit = 1 if raw_bit else 0
        fb = ((crc >> 14) & 1) ^ bit
        crc = (crc << 1) & 0x7FFF
        if fb:
            crc ^= CRC15_POLY
    return crc


def stuff_bits(bits: Sequence[int]) -> Tuple[List[int], int]:
    """Apply CAN bit stuffing to SOF..CRC: 5 identical bits insert 1 opposite bit.

    Returns (stuffed_bits, stuff_count).
    """
    out: List[int] = []
    stuff_count = 0
    run_bit: Optional[int] = None
    run_len = 0
    for raw_bit in bits:
        bit = 1 if raw_bit else 0
        out.append(bit)
        if bit == run_bit:
            run_len += 1
        else:
            run_bit = bit
            run_len = 1
        if run_len == 5:
            stuff = bit ^ 1
            out.append(stuff)
            stuff_count += 1
            run_bit = stuff
            run_len = 1
    return out, stuff_count


def unstuff_bits(stuffed_bits: Sequence[int]) -> Tuple[List[int], int]:
    """Destuff a SOF..CRC bit stream, verifying every run of 5 has an opposite stuff bit.

    Returns (destuffed_bits, stuff_count). Raises CanCodecError on stuff violation.
    """
    out: List[int] = []
    stuff_count = 0
    run_bit: Optional[int] = None
    run_len = 0
    for idx, raw_bit in enumerate(stuffed_bits):
        bit = 1 if raw_bit else 0
        if run_len == 5:
            expected_stuff = run_bit ^ 1  # type: ignore[operator]
            if bit != expected_stuff:
                raise CanCodecError(
                    f"stuff error at stuffed bit {idx}: expected {expected_stuff}, got {bit}"
                )
            stuff_count += 1
            run_bit = bit
            run_len = 1
            continue
        out.append(bit)
        if bit == run_bit:
            run_len += 1
        else:
            run_bit = bit
            run_len = 1
    return out, stuff_count


def validate_frame_args(frame_id: int, dlc: int, data: Sequence[int]) -> bytes:
    if not (0 <= frame_id <= 0x7FF):
        raise CanCodecError(f"standard ID out of range 0..0x7FF: {frame_id:#x}")
    if not (0 <= dlc <= 8):
        raise CanCodecError(f"DLC out of range 0..8: {dlc}")
    raw = bytes(data)
    if len(raw) != dlc:
        raise CanCodecError(f"data length {len(raw)} does not match DLC {dlc}")
    return raw


def pack_destuffed_sof_to_data(frame_id: int, dlc: int, data: Sequence[int]) -> List[int]:
    """Pack destuffed SOF, 11-bit ID, RTR=0, IDE=0, r0=0, DLC, and Data bytes (MSB first)."""
    payload = validate_frame_args(frame_id, dlc, data)
    bits: List[int] = [0]  # SOF = dominant 0
    bits.extend(int_to_bits(frame_id, 11))
    bits.extend((0, 0, 0))  # RTR=0, IDE=0, r0=0
    bits.extend(int_to_bits(dlc, 4))
    for byte in payload:
        bits.extend(int_to_bits(byte, 8))
    return bits


def pack_frame(frame_id: int, dlc: int, data: Sequence[int] = b"") -> EncodedCanFrame:
    """Pack and bit-stuff a complete standard CAN data frame.

    Wire order:
      stuffed(SOF..CRC) + CRC_delim(1) + ACK_slot(1) + ACK_delim(1) + EOF(7x1)
    """
    payload = validate_frame_args(frame_id, dlc, data)
    sof_to_data = pack_destuffed_sof_to_data(frame_id, dlc, payload)
    crc_val = crc15(sof_to_data)
    sof_to_crc = sof_to_data + int_to_bits(crc_val, 15)
    stuffed, stuff_count = stuff_bits(sof_to_crc)
    trailer = [1, 1, 1] + [1] * 7
    ack_idx = len(stuffed) + 1
    wire = stuffed + trailer
    return EncodedCanFrame(
        frame_id=frame_id,
        dlc=dlc,
        data=payload,
        crc=crc_val,
        destuffed_sof_to_data=tuple(sof_to_data),
        destuffed_sof_to_crc=tuple(sof_to_crc),
        stuffed_sof_to_crc=tuple(stuffed),
        wire_bits=tuple(wire),
        ack_bit_index=ack_idx,
        stuff_count=stuff_count,
    )


class CanFrameDecoder:
    """Streaming bit-by-bit CAN standard frame destuffer, field splitter, and checker.

    As soon as the 15th CRC bit is fed, `bits_until_ack_slot` reports how many
    full bit slots remain before the ACK slot begins (1 if CRC_DELIM is next,
    2 if a trailing stuff bit precedes CRC_DELIM).
    """

    def __init__(self) -> None:
        self.reset()

    def reset(self) -> None:
        self.state = "WAIT_SOF"
        self.stuffed_sof_to_crc: List[int] = []
        self.destuffed: List[int] = []
        self.run_bit: Optional[int] = None
        self.run_len = 0
        self.stuff_count = 0
        self.dlc: Optional[int] = None
        self.target_destuffed_len: Optional[int] = None
        self.crc_delim: Optional[int] = None
        self.ack_slot: Optional[int] = None
        self.ack_delim: Optional[int] = None
        self.eof: List[int] = []
        self.errors: List[str] = []

    @property
    def done(self) -> bool:
        return self.state == "DONE"

    @property
    def failed(self) -> bool:
        return len(self.errors) > 0

    @property
    def bits_until_ack_slot(self) -> Optional[int]:
        if self.state == "CRC_DELIM":
            return 1
        if self.state == "TRAILING_STUFF":
            return 2
        if self.state == "ACK_SLOT":
            return 0
        return None

    def feed_bit(self, raw_bit: int) -> None:
        bit = 1 if raw_bit else 0
        if self.state == "WAIT_SOF":
            if bit != 0:
                self.errors.append(f"expected SOF dominant 0, got {bit}")
                return
            self.stuffed_sof_to_crc.append(bit)
            self.destuffed.append(bit)
            self.run_bit = 0
            self.run_len = 1
            self.state = "STUFFED_BODY"
            return

        if self.state == "STUFFED_BODY":
            self.stuffed_sof_to_crc.append(bit)
            if self.run_len == 5:
                expected_stuff = self.run_bit ^ 1  # type: ignore[operator]
                if bit != expected_stuff:
                    self.errors.append(
                        f"stuff error at bit {len(self.stuffed_sof_to_crc) - 1}: "
                        f"expected {expected_stuff}, got {bit}"
                    )
                self.stuff_count += 1
                self.run_bit = bit
                self.run_len = 1
                return

            self.destuffed.append(bit)
            if bit == self.run_bit:
                self.run_len += 1
            else:
                self.run_bit = bit
                self.run_len = 1

            n = len(self.destuffed)
            if n == 19:
                dlc_val = bits_to_int(self.destuffed[15:19])
                self.dlc = dlc_val
                if dlc_val > 8:
                    self.errors.append(f"invalid DLC {dlc_val} (> 8)")
                    self.state = "ERROR"
                    return
                self.target_destuffed_len = 34 + 8 * dlc_val

            if self.target_destuffed_len is not None and n == self.target_destuffed_len:
                if self.run_len == 5:
                    self.state = "TRAILING_STUFF"
                else:
                    self.state = "CRC_DELIM"
            return

        if self.state == "TRAILING_STUFF":
            self.stuffed_sof_to_crc.append(bit)
            expected_stuff = self.run_bit ^ 1  # type: ignore[operator]
            if bit != expected_stuff:
                self.errors.append(
                    f"trailing CRC stuff error at bit {len(self.stuffed_sof_to_crc) - 1}: "
                    f"expected {expected_stuff}, got {bit}"
                )
            self.stuff_count += 1
            self.run_bit = bit
            self.run_len = 1
            self.state = "CRC_DELIM"
            return

        if self.state == "CRC_DELIM":
            self.crc_delim = bit
            if bit != 1:
                self.errors.append(f"CRC delimiter must be recessive (1), got {bit}")
            self.state = "ACK_SLOT"
            return

        if self.state == "ACK_SLOT":
            self.ack_slot = bit
            self.state = "ACK_DELIM"
            return

        if self.state == "ACK_DELIM":
            self.ack_delim = bit
            if bit != 1:
                self.errors.append(f"ACK delimiter must be recessive (1), got {bit}")
            self.state = "EOF"
            return

        if self.state == "EOF":
            self.eof.append(bit)
            if bit != 1:
                self.errors.append(
                    f"EOF bit {len(self.eof) - 1} must be recessive (1), got {bit}"
                )
            if len(self.eof) == 7:
                self.state = "DONE"
            return

        if self.state in ("DONE", "ERROR"):
            self.errors.append(f"unexpected extra bit {bit} in state {self.state}")

    def finalize(self) -> DecodedCanFrame:
        errs = list(self.errors)
        if self.state != "DONE":
            errs.append(f"incomplete frame (state={self.state})")

        d = self.destuffed
        sof = d[0] if len(d) >= 1 else -1
        if sof != 0:
            errs.append(f"SOF must be 0, got {sof}")
        frame_id = bits_to_int(d[1:12]) if len(d) >= 12 else -1
        rtr = d[12] if len(d) >= 13 else -1
        ide = d[13] if len(d) >= 14 else -1
        r0 = d[14] if len(d) >= 15 else -1
        dlc = bits_to_int(d[15:19]) if len(d) >= 19 else -1

        if len(d) >= 15:
            if rtr != 0:
                errs.append(f"RTR must be 0, got {rtr}")
            if ide != 0:
                errs.append(f"IDE must be 0, got {ide}")
            if r0 != 0:
                errs.append(f"r0 must be 0, got {r0}")

        payload = b""
        got_crc = -1
        calc_crc = -1
        if 0 <= dlc <= 8 and len(d) >= 34 + 8 * dlc:
            data_bits = d[19 : 19 + 8 * dlc]
            payload = bytes(
                bits_to_int(data_bits[i * 8 : (i + 1) * 8]) for i in range(dlc)
            )
            crc_bits = d[19 + 8 * dlc : 34 + 8 * dlc]
            got_crc = bits_to_int(crc_bits)
            calc_crc = crc15(d[: 19 + 8 * dlc])
            if got_crc != calc_crc:
                errs.append(
                    f"CRC mismatch: wire={got_crc:#06x}, computed={calc_crc:#06x}"
                )

        if self.crc_delim != 1:
            if "CRC delimiter" not in " ".join(errs):
                errs.append(f"CRC delimiter invalid: {self.crc_delim}")
        if self.ack_delim != 1:
            if "ACK delimiter" not in " ".join(errs):
                errs.append(f"ACK delimiter invalid: {self.ack_delim}")
        if len(self.eof) != 7 or any(b != 1 for b in self.eof):
            if "EOF" not in " ".join(errs):
                errs.append(f"EOF invalid: {self.eof}")

        return DecodedCanFrame(
            frame_id=frame_id,
            rtr=rtr,
            ide=ide,
            r0=r0,
            dlc=dlc,
            data=payload,
            crc=got_crc,
            computed_crc=calc_crc,
            crc_delim=self.crc_delim if self.crc_delim is not None else -1,
            ack_slot=self.ack_slot if self.ack_slot is not None else -1,
            ack_delim=self.ack_delim if self.ack_delim is not None else -1,
            eof=tuple(self.eof),
            stuff_count=self.stuff_count,
            stuffed_sof_to_crc_bits=tuple(self.stuffed_sof_to_crc),
            destuffed_sof_to_crc_bits=tuple(self.destuffed),
            errors=tuple(errs),
        )


def unpack_frame(wire_bits: Sequence[int]) -> DecodedCanFrame:
    """Decode a full wire frame (SOF through EOF) and run all field/CRC/stuff/marker checks."""
    dec = CanFrameDecoder()
    for idx, bit in enumerate(wire_bits):
        dec.feed_bit(bit)
        if dec.state == "ERROR":
            break
        if dec.done:
            if idx + 1 < len(wire_bits):
                dec.errors.append(
                    f"unexpected {len(wire_bits) - idx - 1} trailing bit(s) after EOF"
                )
            break
    return dec.finalize()


def verify_lock_vectors() -> None:
    """Lock the codec against the two specification reference vectors."""
    enc1 = pack_frame(LOCK_VEC1_ID, LOCK_VEC1_DLC, b"")
    assert enc1.crc == LOCK_VEC1_CRC, (
        f"lock vector 1 CRC {enc1.crc:#06x} != {LOCK_VEC1_CRC:#06x}"
    )
    assert enc1.stuff_count == 1, f"lock vector 1 stuff_count {enc1.stuff_count} != 1"
    got_str = "".join(str(b) for b in enc1.stuffed_sof_to_crc)
    assert got_str == LOCK_VEC1_STUFFED_STR, (
        f"lock vector 1 stream mismatch:\n got: {got_str}\nwant: {LOCK_VEC1_STUFFED_STR}"
    )
    dec1 = unpack_frame(enc1.wire_bits)
    assert dec1.ok, dec1.errors
    assert (dec1.frame_id, dec1.dlc, dec1.data) == (LOCK_VEC1_ID, LOCK_VEC1_DLC, b"")

    enc2 = pack_frame(LOCK_VEC2_ID, LOCK_VEC2_DLC, b"")
    assert enc2.crc == LOCK_VEC2_CRC, (
        f"lock vector 2 CRC {enc2.crc:#06x} != {LOCK_VEC2_CRC:#06x}"
    )
    dec2 = unpack_frame(enc2.wire_bits)
    assert dec2.ok, dec2.errors
    assert (dec2.frame_id, dec2.dlc, dec2.data) == (LOCK_VEC2_ID, LOCK_VEC2_DLC, b"")


verify_lock_vectors()
