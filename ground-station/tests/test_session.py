import asyncio
import struct

import pytest

from flybrix_ground_station.codec import decode_frame, encode_frame
from flybrix_ground_station.models import (
    SAFETY_ARMED,
    SAFETY_DISARMED,
    STATUS_ARMED,
    AttitudeSetpoint,
    SafetyTelemetry,
    SetpointLimits,
)
from flybrix_ground_station.session import GroundStationSession, SessionConfig
from flybrix_ground_station.transport import FakeTransport


def state_wire(status, version=1, mode=SAFETY_DISARMED):
    mask = (1 << 1) | (1 << 27)
    return encode_frame(struct.pack("<BIHBB", 0, mask, status, version, mode))


def rc_body(wire):
    frame = wire[1:] if wire.startswith(b"\x00") else wire
    return struct.unpack("<BhhhhB", decode_frame(frame)[5:])


def test_startup_stale_and_version_mismatch_cannot_arm():
    session = GroundStationSession(FakeTransport(), clock_ns=lambda: 1_000_000_000)
    with pytest.raises(RuntimeError):
        session.arm()
    session.telemetry = SafetyTelemetry(2, SAFETY_DISARMED, 0, 1_000_000_000)
    with pytest.raises(RuntimeError):
        session.arm()
    session.telemetry = SafetyTelemetry(1, SAFETY_DISARMED, 0, 0)
    with pytest.raises(RuntimeError):
        session.arm()


def test_explicit_arm_holds_zero_until_status_armed_then_allows_bounded_throttle():
    now = 1_000_000_000
    config = SessionConfig(limits=SetpointLimits(100, 100, 100, 500))
    session = GroundStationSession(FakeTransport(), config, clock_ns=lambda: now)
    session.handle_bytes(state_wire(0), now)
    session.arm(now)
    session.set_attitude(AttitudeSetpoint(200, -200, 200, 900))
    enabled, throttle, pitch, roll, yaw, aux = rc_body(session.command_wire(now)[0])
    assert (enabled, throttle, pitch, roll, yaw, aux) == (1, 0, -100, 100, 100, 1)

    session.handle_bytes(state_wire(STATUS_ARMED, mode=SAFETY_ARMED), now + 1)
    enabled, throttle, pitch, roll, yaw, aux = rc_body(session.command_wire(now + 1)[0])
    assert (enabled, throttle, pitch, roll, yaw, aux) == (1, 500, -100, 100, 100, 1)


def test_kill_latches_and_sends_immediate_disabled_burst():
    async def scenario():
        fake = FakeTransport()
        await fake.connect()
        session = GroundStationSession(fake, SessionConfig(disarm_burst=2), clock_ns=lambda: 10)
        session.telemetry = SafetyTelemetry(1, SAFETY_DISARMED, 0, 10)
        session.arm(10)
        await session.kill()
        assert session.latched_disarmed and not session.arm_requested
        assert len(fake.sent) == 2
        assert all(rc_body(wire) == (0, 0, 0, 0, 0, 0) for wire in fake.sent)

    asyncio.run(scenario())


def test_transport_disconnect_attempts_final_disarm_and_records_watchdog_expectation():
    async def scenario():
        fake = FakeTransport([None])
        session = GroundStationSession(fake, SessionConfig(disarm_burst=2))
        await session.run(asyncio.Event())
        assert session.delivery_unknown
        assert fake.closed
        assert fake.sent  # telemetry setup and at least one final-disarm attempt

    asyncio.run(scenario())


def test_arm_requires_zero_requested_throttle():
    session = GroundStationSession(FakeTransport(), clock_ns=lambda: 10)
    session.telemetry = SafetyTelemetry(1, SAFETY_DISARMED, 0, 10)
    session.set_attitude(AttitudeSetpoint(throttle=1))
    with pytest.raises(RuntimeError, match="zero throttle"):
        session.arm(10)


def test_receive_metrics_count_decoded_frames_not_transport_chunks():
    session = GroundStationSession(FakeTransport())
    wire = state_wire(0)
    split = len(wire) // 2
    session.handle_bytes(wire[:split], 10)
    assert session.metrics.rx_times == []
    session.handle_bytes(wire[split:], 20)
    session.handle_bytes(wire + wire, 30)
    assert session.metrics.rx_times == [20, 30, 30]


def test_rate_validation():
    with pytest.raises(ValueError):
        SessionConfig(rate_hz=19)
    with pytest.raises(ValueError):
        SessionConfig(rate_hz=41)
