import pytest

from flybrix_ground_station.models import AttitudeSetpoint, SafetyTelemetry, SetpointLimits


def test_model_bounds_and_validation():
    limits = SetpointLimits(roll=10, pitch=20, yaw_rate=30, throttle=40)
    assert AttitudeSetpoint(99, -99, 99, -1).bounded(limits) == AttitudeSetpoint(10, -20, 30, 0)
    with pytest.raises(ValueError):
        SetpointLimits(throttle=5000)
    with pytest.raises(TypeError):
        AttitudeSetpoint(roll=1.5)
    with pytest.raises(ValueError):
        SafetyTelemetry(1, 9, 0, 0)


def test_safety_freshness_is_receipt_time_based():
    telemetry = SafetyTelemetry(1, 0, 0, 100)
    assert telemetry.is_fresh(150, 50)
    assert not telemetry.is_fresh(151, 50)
    assert not telemetry.is_fresh(99, 50)
