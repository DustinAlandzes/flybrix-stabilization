import struct
from pathlib import Path

import pytest

from flybrix_ground_station.codec import (
    CodecError,
    FrameStreamDecoder,
    ResponseMessage,
    StateMessage,
    build_serial_rc_payload,
    decode_frame,
    decode_payload,
    encode_frame,
    encode_serial_rc,
)
from flybrix_ground_station.models import AttitudeSetpoint, SetpointLimits

GOLDEN = Path(__file__).parents[2] / "crates/flybrix-proto/tests/golden_vectors.txt"


def vectors():
    result = {}
    for line in GOLDEN.read_text().splitlines():
        name, payload_hex, wire_hex = line.split()
        result[name] = (b"" if payload_hex == "-" else bytes.fromhex(payload_hex), bytes.fromhex(wire_hex))
    return result


@pytest.mark.parametrize("name", ["set_serial_rc_basic", "set_serial_rc_zeros", "set_serial_rc_extremes", "state_safety_failsafe", "response_serial_rc_ack", "cobs_run_253", "cobs_mixed_300"])
def test_shared_golden_vectors(name):
    payload, wire = vectors()[name]
    assert encode_frame(payload) == wire
    assert decode_frame(wire) == payload


def test_serial_rc_layout_and_bounds_before_encoding():
    payload = build_serial_rc_payload(
        AttitudeSetpoint(roll=9999, pitch=-9999, yaw_rate=9999, throttle=9999),
        SetpointLimits(roll=100, pitch=200, yaw_rate=300, throttle=400),
        enabled=True,
        arm=True,
    )
    assert len(encode_frame(payload)) == 18
    enabled, throttle, pitch, roll, yaw, aux = struct.unpack("<BhhhhB", payload[5:])
    assert (enabled, throttle, pitch, roll, yaw, aux) == (1, 400, -200, 100, 300, 1)


def test_state_and_response_decode_shared_vectors():
    data = vectors()
    state = decode_payload(data["state_safety_failsafe"][0])
    assert state == StateMessage(1 << 27, None, 1, 2)
    response = decode_payload(data["response_serial_rc_ack"][0])
    assert response == ResponseMessage(1 | (1 << 18), 1 << 18)


def test_stream_fragmentation_corruption_drop_and_recovery():
    good = encode_serial_rc(
        AttitudeSetpoint(), SetpointLimits(), enabled=False, arm=False
    )
    decoder = FrameStreamDecoder()
    payloads = []
    for chunk in (good[:2], good[2:7], good[7:]):
        decoded, errors = decoder.feed(chunk)
        assert not errors
        payloads.extend(decoded)
    assert len(payloads) == 1

    bad = bytearray(good)
    bad[3] ^= 0x55
    decoded, errors = decoder.feed(bytes(bad) + good)
    assert len(errors) == 1
    assert len(decoded) == 1

    truncated = b"\x05\x01\x00"
    decoded, errors = decoder.feed(truncated)
    assert not decoded and errors


def test_stream_overflow_discards_through_delimiter_before_recovery():
    good = encode_serial_rc(
        AttitudeSetpoint(), SetpointLimits(), enabled=False, arm=False
    )
    decoder = FrameStreamDecoder(max_encoded=20)
    valid_looking_tail = good[:-1]
    decoded, errors = decoder.feed(b"\x55" * 21 + valid_looking_tail + b"\x00" + good)
    assert errors == ["frame overflow"]
    assert decoded == [decode_frame(good)]


def test_malformed_payloads_are_rejected():
    with pytest.raises(CodecError, match="short"):
        decode_payload(b"\x00")
    with pytest.raises(CodecError, match="wrong length"):
        decode_payload(struct.pack("<BI", 0, 1 << 27) + b"\x01")
    with pytest.raises(CodecError):
        decode_frame(b"\x03\x01\x00")
