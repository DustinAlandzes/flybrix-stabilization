from pathlib import Path

from flybrix_ground_station.replay import replay_file

FIXTURE = Path(__file__).parent / "fixtures/session.jsonl"


def test_replay_is_deterministic_and_normalized():
    first = replay_file(FIXTURE, normalize=True)
    second = replay_file(FIXTURE, normalize=True)
    assert first == second
    assert first[0]["timestamp_ns"] == 0
    assert any(item["type"] == "state" for item in first)
