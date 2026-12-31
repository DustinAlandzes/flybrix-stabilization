"""Bounded values crossing the ground-station/firmware boundary."""

from dataclasses import dataclass

ANGLE_MAX = 2047
THROTTLE_MAX = 4095
SAFETY_PROTOCOL_VERSION = 1
SAFETY_DISARMED = 0
SAFETY_ARMED = 1
SAFETY_FAILSAFE = 2
STATUS_ARMED = 1 << 10


@dataclass(frozen=True, slots=True)
class SetpointLimits:
    roll: int = ANGLE_MAX
    pitch: int = ANGLE_MAX
    yaw_rate: int = ANGLE_MAX
    throttle: int = THROTTLE_MAX

    def __post_init__(self) -> None:
        if not 0 <= self.roll <= ANGLE_MAX:
            raise ValueError("roll limit must be in 0..2047")
        if not 0 <= self.pitch <= ANGLE_MAX:
            raise ValueError("pitch limit must be in 0..2047")
        if not 0 <= self.yaw_rate <= ANGLE_MAX:
            raise ValueError("yaw-rate limit must be in 0..2047")
        if not 0 <= self.throttle <= THROTTLE_MAX:
            raise ValueError("throttle limit must be in 0..4095")


@dataclass(frozen=True, slots=True)
class AttitudeSetpoint:
    roll: int = 0
    pitch: int = 0
    yaw_rate: int = 0
    throttle: int = 0

    def __post_init__(self) -> None:
        for name in ("roll", "pitch", "yaw_rate", "throttle"):
            if not isinstance(getattr(self, name), int):
                raise TypeError(f"{name} must be an integer count")

    def bounded(self, limits: SetpointLimits) -> "AttitudeSetpoint":
        return AttitudeSetpoint(
            roll=max(-limits.roll, min(limits.roll, self.roll)),
            pitch=max(-limits.pitch, min(limits.pitch, self.pitch)),
            yaw_rate=max(-limits.yaw_rate, min(limits.yaw_rate, self.yaw_rate)),
            throttle=max(0, min(limits.throttle, self.throttle)),
        )


@dataclass(frozen=True, slots=True)
class SafetyTelemetry:
    protocol_version: int
    core_mode: int
    status: int
    received_ns: int

    def __post_init__(self) -> None:
        if not 0 <= self.protocol_version <= 0xFF:
            raise ValueError("protocol version must fit u8")
        if self.core_mode not in (SAFETY_DISARMED, SAFETY_ARMED, SAFETY_FAILSAFE):
            raise ValueError("unknown safety core mode")
        if not 0 <= self.status <= 0xFFFF:
            raise ValueError("status must fit u16")
        if self.received_ns < 0:
            raise ValueError("received_ns must be non-negative")

    def is_fresh(self, now_ns: int, timeout_ns: int) -> bool:
        return now_ns >= self.received_ns and now_ns - self.received_ns <= timeout_ns

    @property
    def firmware_armed(self) -> bool:
        return bool(self.status & STATUS_ARMED)
