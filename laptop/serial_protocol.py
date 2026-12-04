"""Versioned ASCII attitude framing and CRC validation."""

from __future__ import annotations

from dataclasses import dataclass

START_MARKER = "@"
PROTOCOL_VERSION = 1
MAX_FRAME_LENGTH = 96
UINT32_MAX = (1 << 32) - 1
UINT64_MAX = (1 << 64) - 1
FLAG_MAGNETIC_HEADING_USED = 1 << 0
FLAG_TRANSMISSION_ERROR_SEEN = 1 << 1


class ProtocolError(ValueError):
    """Raised when an incoming telemetry line is malformed or fails CRC."""


@dataclass(frozen=True)
class AttitudePacket:
    sequence: int
    timestamp_ms: int
    roll_deg: float
    pitch_deg: float
    yaw_deg: float
    flags: int

    @property
    def magnetic_heading_used(self) -> bool:
        return bool(self.flags & FLAG_MAGNETIC_HEADING_USED)

    @property
    def transmission_error_seen(self) -> bool:
        return bool(self.flags & FLAG_TRANSMISSION_ERROR_SEEN)


def crc16_ccitt_false(data: bytes) -> int:
    """CRC-16/CCITT-FALSE: poly 0x1021, init 0xFFFF, xorout 0."""
    crc = 0xFFFF
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


def encode_frame(
    sequence: int,
    timestamp_ms: int,
    roll_cdeg: int,
    pitch_cdeg: int,
    yaw_cdeg: int,
    flags: int = 0,
) -> bytes:
    """Encode a firmware-compatible test frame, including start/end markers."""
    payload = (
        f"{PROTOCOL_VERSION},{sequence},{timestamp_ms},"
        f"{roll_cdeg},{pitch_cdeg},{yaw_cdeg},{flags}"
    ).encode("ascii")
    checksum = crc16_ccitt_false(payload)
    return b"@" + payload + f"*{checksum:04X}\n".encode("ascii")


def parse_frame(line: bytes | str) -> AttitudePacket:
    """Parse one complete newline-delimited frame or raise ProtocolError."""
    try:
        text = line.decode("ascii") if isinstance(line, bytes) else line
    except UnicodeDecodeError as exc:
        raise ProtocolError("frame is not ASCII") from exc

    text = text.rstrip("\r\n")
    if not text or len(text) > MAX_FRAME_LENGTH:
        raise ProtocolError("empty or oversized frame")
    if not text.startswith(START_MARKER) or text.count("*") != 1:
        raise ProtocolError("missing start marker or checksum delimiter")

    payload_text, checksum_text = text[1:].split("*")
    if len(checksum_text) != 4 or any(
        character not in "0123456789ABCDEFabcdef" for character in checksum_text
    ):
        raise ProtocolError("checksum must contain four hexadecimal digits")
    try:
        expected_crc = int(checksum_text, 16)
        payload = payload_text.encode("ascii")
        fields = payload_text.split(",")
        if len(fields) != 7:
            raise ProtocolError("expected seven comma-separated fields")
        version, sequence, timestamp_ms, roll, pitch, yaw, flags = map(int, fields)
        if any(str(value) != field for value, field in zip(
            (version, sequence, timestamp_ms, roll, pitch, yaw, flags), fields
        )):
            raise ProtocolError("fields must use canonical decimal notation")
    except (ValueError, UnicodeEncodeError) as exc:
        raise ProtocolError("invalid numeric field or checksum") from exc

    if crc16_ccitt_false(payload) != expected_crc:
        raise ProtocolError("CRC mismatch")
    if version != PROTOCOL_VERSION:
        raise ProtocolError(f"unsupported protocol version {version}")
    if not 0 <= sequence <= UINT32_MAX:
        raise ProtocolError("sequence outside uint32 range")
    if not 0 <= timestamp_ms <= UINT64_MAX:
        raise ProtocolError("timestamp outside uint64 range")
    if any(not -18000 <= angle <= 18000 for angle in (roll, pitch, yaw)):
        raise ProtocolError("angle outside -180.00..180.00 degree range")
    if flags & ~(FLAG_MAGNETIC_HEADING_USED | FLAG_TRANSMISSION_ERROR_SEEN):
        raise ProtocolError("unknown flags for protocol version 1")

    return AttitudePacket(
        sequence=sequence,
        timestamp_ms=timestamp_ms,
        roll_deg=roll / 100.0,
        pitch_deg=pitch / 100.0,
        yaw_deg=yaw / 100.0,
        flags=flags,
    )


def sequence_is_newer(sequence: int, previous: int) -> bool:
    """Compare wrapping uint32 sequence numbers using half-range ordering."""
    distance = (sequence - previous) & UINT32_MAX
    return 0 < distance < (1 << 31)
