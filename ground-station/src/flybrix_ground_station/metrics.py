"""Metrics derived only from observed log events."""

import math
from collections import deque
from collections.abc import Iterable
from dataclasses import dataclass, field
from typing import Any


def _rate(times: list[int]) -> float | None:
    if len(times) < 2 or times[-1] == times[0]:
        return None
    return (len(times) - 1) * 1_000_000_000 / (times[-1] - times[0])


def _percentile(values: list[int], fraction: float) -> float | None:
    if not values:
        return None
    ordered = sorted(values)
    position = (len(ordered) - 1) * fraction
    lower = math.floor(position)
    upper = math.ceil(position)
    if lower == upper:
        return float(ordered[lower])
    return ordered[lower] + (ordered[upper] - ordered[lower]) * (position - lower)


@dataclass(slots=True)
class LinkMetrics:
    tx_times: list[int] = field(default_factory=list)
    rx_times: list[int] = field(default_factory=list)
    pending: deque[tuple[int, int]] = field(default_factory=deque)
    ack_rtt_ns: list[int] = field(default_factory=list)
    ack_successes: int = 0
    ack_responses: int = 0

    def note_tx(self, timestamp_ns: int, mask: int | None = None) -> None:
        self.tx_times.append(timestamp_ns)
        if mask is not None and mask & 1:
            self.pending.append((mask, timestamp_ns))

    def note_rx(self, timestamp_ns: int) -> None:
        self.rx_times.append(timestamp_ns)

    def note_ack(self, timestamp_ns: int, mask: int, ack: int) -> None:
        match_index = next((i for i, item in enumerate(self.pending) if item[0] == mask), None)
        if match_index is None:
            return
        _, sent_ns = self.pending[match_index]
        del self.pending[match_index]
        self.ack_responses += 1
        requested = mask & ~1
        if ack & requested == requested:
            self.ack_successes += 1
        self.ack_rtt_ns.append(timestamp_ns - sent_ns)

    def report(self) -> dict[str, Any]:
        tx_intervals = [b - a for a, b in zip(self.tx_times, self.tx_times[1:])]
        rx_intervals = [b - a for a, b in zip(self.rx_times, self.rx_times[1:])]

        def interval_stats(values: list[int]) -> dict[str, float | int | None]:
            if not values:
                return {"jitter_ns": None, "max_gap_ns": None}
            mean = sum(values) / len(values)
            variance = sum((value - mean) ** 2 for value in values) / len(values)
            return {"jitter_ns": math.sqrt(variance), "max_gap_ns": max(values)}

        return {
            "tx_observed_hz": _rate(self.tx_times),
            "rx_observed_hz": _rate(self.rx_times),
            "tx": interval_stats(tx_intervals),
            "rx": interval_stats(rx_intervals),
            "ack_response_delivery_rate": (
                self.ack_responses / (self.ack_responses + len(self.pending))
                if self.ack_responses or self.pending
                else None
            ),
            "ack_acceptance_rate": (
                self.ack_successes / self.ack_responses if self.ack_responses else None
            ),
            "ack_requests": self.ack_responses + len(self.pending),
            "ack_responses": self.ack_responses,
            "ack_outstanding": len(self.pending),
            "ack_rtt_ns": {
                "p50": _percentile(self.ack_rtt_ns, 0.50),
                "p95": _percentile(self.ack_rtt_ns, 0.95),
                "p99": _percentile(self.ack_rtt_ns, 0.99),
            },
            "latency_note": "ACK RTT is not command-to-effect latency; measure effect on hardware.",
        }


def metrics_from_records(records: Iterable[dict[str, Any]]) -> LinkMetrics:
    from .codec import FrameStreamDecoder

    metrics = LinkMetrics()
    decoder = FrameStreamDecoder()
    for item in records:
        timestamp_ns = item["timestamp_ns"]
        if item["type"] == "tx":
            metrics.note_tx(timestamp_ns, item.get("command_mask"))
        elif item["type"] == "rx":
            payloads, _ = decoder.feed(bytes.fromhex(item["wire_hex"]))
            for _ in payloads:
                metrics.note_rx(timestamp_ns)
        elif item["type"] == "state" and item.get("message") == "response":
            metrics.note_ack(timestamp_ns, item["mask"], item["ack"])
    return metrics
