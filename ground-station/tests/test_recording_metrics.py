import json
from io import StringIO

import pytest

from flybrix_ground_station.codec import encode_frame
from flybrix_ground_station.metrics import LinkMetrics, metrics_from_records
from flybrix_ground_station.recording import JsonlRecorder, canonical_json, read_jsonl, wire_record


def test_exact_jsonl_round_trip(tmp_path):
    path = tmp_path / "capture.jsonl"
    item = wire_record("tx", 10, b"\x00\xff", command_mask=3)
    with path.open("w", encoding="utf-8") as stream:
        JsonlRecorder(stream).write(item)
    assert path.read_text() == canonical_json(item) + "\n"
    assert read_jsonl(path) == [item]


def test_recorder_rejects_nonmonotonic_events():
    recorder = JsonlRecorder(StringIO())
    recorder.write({"type": "action", "timestamp_ns": 2})
    with pytest.raises(ValueError, match="monotonic"):
        recorder.write({"type": "action", "timestamp_ns": 1})


def test_record_metrics_reassemble_frames_across_raw_chunks():
    wire = encode_frame(b"payload")
    split = len(wire) // 2
    records = [
        wire_record("rx", 10, wire[:split]),
        wire_record("rx", 20, wire[split:] + wire),
    ]
    assert metrics_from_records(records).rx_times == [20, 20]


def test_stable_observed_metrics_and_fifo_ack_matching():
    metrics = LinkMetrics()
    mask = 1 | (1 << 18)
    for timestamp in (0, 25_000_000, 50_000_000):
        metrics.note_tx(timestamp, mask)
    for timestamp in (5_000_000, 35_000_000, 65_000_000):
        metrics.note_rx(timestamp)
    metrics.note_ack(10_000_000, mask, 1 << 18)
    metrics.note_ack(40_000_000, mask, 0)
    report = metrics.report()
    assert report["tx_observed_hz"] == 40.0
    assert report["rx_observed_hz"] == pytest.approx(100 / 3)
    assert report["ack_response_delivery_rate"] == pytest.approx(2 / 3)
    assert report["ack_acceptance_rate"] == 0.5
    assert report["ack_requests"] == 3
    assert report["ack_responses"] == 2
    assert report["ack_outstanding"] == 1
    assert report["ack_rtt_ns"]["p50"] == 12_500_000
    assert "not command-to-effect" in report["latency_note"]
    assert "BLE" not in json.dumps(report)


def test_ack_delivery_rate_counts_unanswered_requests():
    metrics = LinkMetrics()
    mask = 1 | (1 << 18)
    for timestamp in range(10):
        metrics.note_tx(timestamp, mask)
    metrics.note_ack(10, mask, 1 << 18)
    report = metrics.report()
    assert report["ack_response_delivery_rate"] == 0.1
    assert report["ack_acceptance_rate"] == 1.0
    assert report["ack_outstanding"] == 9
