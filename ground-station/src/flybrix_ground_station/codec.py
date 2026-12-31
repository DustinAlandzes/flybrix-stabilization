"""Exact Flybrix little-endian XOR/COBS wire codec."""

import struct
from dataclasses import dataclass

from .models import AttitudeSetpoint, SetpointLimits

MESSAGE_STATE = 0
MESSAGE_COMMAND = 1
MESSAGE_RESPONSE = 255
CMD_REQ_RESPONSE = 0
CMD_REQ_ENABLE_ITERATION = 4
CMD_SET_STATE_MASK = 14
CMD_SET_STATE_DELAY = 15
CMD_SET_SERIAL_RC = 18
STATE_STATUS = 1
STATE_SAFETY = 27
AUX1_LOW = 1
FIELD_SIZES = (
    4, 2, 2, 2, 2, 12, 12, 12, 2, 4, 12, 1, 8, 16,
    24, 24, 24, 24, 24, 24, 24, 24, 16, 12, 12, 4, 4, 2,
)


class CodecError(ValueError):
    """A frame or payload does not match the Flybrix protocol."""


@dataclass(frozen=True, slots=True)
class StateMessage:
    mask: int
    status: int | None
    safety_version: int | None
    safety_mode: int | None


@dataclass(frozen=True, slots=True)
class ResponseMessage:
    mask: int
    ack: int


def xor_checksum(payload: bytes) -> int:
    value = 0
    for byte in payload:
        value ^= byte
    return value


def _cobs_encode_firmware(data: bytes) -> bytes:
    out = bytearray(b"\x00")
    counter = 0
    for byte in data:
        if out[counter] == 0xFE:
            out[counter] = 0xFF
            counter = len(out)
            out.append(0)
        out[counter] += 1
        if byte:
            out.append(byte)
        else:
            counter = len(out)
            out.append(0)
    return bytes(out)


def _cobs_decode(encoded: bytes) -> bytes:
    if not encoded:
        raise CodecError("empty frame")
    if 0 in encoded:
        raise CodecError("delimiter inside encoded frame")
    out = bytearray()
    offset = 0
    while offset < len(encoded):
        code = encoded[offset]
        offset += 1
        count = code - 1
        end = offset + count
        if end > len(encoded):
            raise CodecError("truncated COBS block")
        out.extend(encoded[offset:end])
        offset = end
        if code < 0xFF and offset < len(encoded):
            out.append(0)
    return bytes(out)


def encode_frame(payload: bytes, *, resync: bool = False) -> bytes:
    source = bytes((xor_checksum(payload),)) + payload + b"\x00"
    frame = _cobs_encode_firmware(source)
    return (b"\x00" if resync else b"") + frame


def decode_frame(frame: bytes) -> bytes:
    encoded = frame.split(b"\x00", 1)[0]
    decoded = _cobs_decode(encoded)
    if not decoded:
        raise CodecError("empty decoded frame")
    if xor_checksum(decoded):
        raise CodecError("checksum mismatch")
    return decoded[1:]


def build_serial_rc_payload(
    setpoint: AttitudeSetpoint,
    limits: SetpointLimits,
    *,
    enabled: bool,
    arm: bool,
    request_ack: bool = False,
) -> bytes:
    bounded = setpoint.bounded(limits)
    mask = (1 << CMD_SET_SERIAL_RC) | (int(request_ack) << CMD_REQ_RESPONSE)
    body = struct.pack(
        "<BhhhhB",
        int(enabled),
        bounded.throttle,
        bounded.pitch,
        bounded.roll,
        bounded.yaw_rate,
        AUX1_LOW if arm else 0,
    )
    return struct.pack("<BI", MESSAGE_COMMAND, mask) + body


def encode_serial_rc(
    setpoint: AttitudeSetpoint,
    limits: SetpointLimits,
    *,
    enabled: bool,
    arm: bool,
    request_ack: bool = False,
    resync: bool = False,
) -> bytes:
    return encode_frame(
        build_serial_rc_payload(
            setpoint, limits, enabled=enabled, arm=arm, request_ack=request_ack
        ),
        resync=resync,
    )


def build_telemetry_request(state_delay_ms: int, *, request_ack: bool = True) -> bytes:
    if not 25 <= state_delay_ms <= 50:
        raise ValueError("state delay must correspond to 20..40 Hz")
    state_mask = (1 << STATE_STATUS) | (1 << STATE_SAFETY)
    mask = (int(request_ack) << CMD_REQ_RESPONSE) | (1 << CMD_SET_STATE_MASK) | (
        1 << CMD_SET_STATE_DELAY
    )
    payload = struct.pack("<BI", MESSAGE_COMMAND, mask)
    payload += struct.pack("<IH", state_mask, state_delay_ms)
    return payload


def decode_payload(payload: bytes) -> StateMessage | ResponseMessage:
    if len(payload) < 5:
        raise CodecError("short message header")
    kind, mask = struct.unpack_from("<BI", payload)
    body = payload[5:]
    if kind == MESSAGE_RESPONSE:
        if len(body) != 4:
            raise CodecError("response has wrong length")
        return ResponseMessage(mask, struct.unpack("<I", body)[0])
    if kind != MESSAGE_STATE:
        raise CodecError(f"unsupported message type {kind}")
    wanted = sum(size for bit, size in enumerate(FIELD_SIZES) if mask & (1 << bit))
    if len(body) != wanted:
        raise CodecError("state has wrong length")
    offset = 0
    status = None
    safety_version = None
    safety_mode = None
    for bit, size in enumerate(FIELD_SIZES):
        if not mask & (1 << bit):
            continue
        if bit == STATE_STATUS:
            status = struct.unpack_from("<H", body, offset)[0]
        elif bit == STATE_SAFETY:
            safety_version, safety_mode = struct.unpack_from("<BB", body, offset)
        offset += size
    return StateMessage(mask, status, safety_version, safety_mode)


class FrameStreamDecoder:
    """Decode arbitrary byte chunks and recover after every delimiter."""

    def __init__(self, max_encoded: int = 1000) -> None:
        self._buffer = bytearray()
        self._discarding = False
        self.max_encoded = max_encoded

    def feed(self, chunk: bytes) -> tuple[list[bytes], list[str]]:
        payloads: list[bytes] = []
        errors: list[str] = []
        for byte in chunk:
            if self._discarding:
                if not byte:
                    self._discarding = False
                continue
            if byte:
                if len(self._buffer) >= self.max_encoded:
                    self._buffer.clear()
                    self._discarding = True
                    errors.append("frame overflow")
                else:
                    self._buffer.append(byte)
                continue
            if not self._buffer:
                continue
            try:
                payloads.append(decode_frame(bytes(self._buffer)))
            except CodecError as exc:
                errors.append(str(exc))
            self._buffer.clear()
        return payloads, errors
