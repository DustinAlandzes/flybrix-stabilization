from pathlib import Path

import pytest

from flybrix_ground_station import replay
from flybrix_ground_station.replay import replay_file

FIXTURE = Path(__file__).parent / "fixtures/session.jsonl"


def test_replay_is_deterministic_and_normalized(monkeypatch):
    def unexpected_sleep(_delay):
        raise AssertionError("speed-zero replay must not sleep")

    monkeypatch.setattr(replay.time, "sleep", unexpected_sleep)
    first = replay_file(FIXTURE, normalize=True, speed=0)
    second = replay_file(FIXTURE, normalize=True, speed=0)
    assert first == second
    assert first[0]["timestamp_ns"] == 0
    assert any(item["type"] == "state" for item in first)


def test_replay_paces_recorded_deltas_at_requested_speed(monkeypatch):
    delays = []
    monkeypatch.setattr(replay.time, "sleep", delays.append)

    replay_file(FIXTURE, speed=2)

    assert delays == pytest.approx([0.0125] * 5)


@pytest.mark.parametrize("speed", [-1, float("nan"), float("inf")])
def test_replay_rejects_invalid_speed(speed):
    with pytest.raises(ValueError, match="finite non-negative"):
        replay_file(FIXTURE, speed=speed)
