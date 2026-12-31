"""Deterministic virtual-clock replay through the production decoder and metrics."""

import math
import time
from pathlib import Path
from typing import Any

from .codec import FrameStreamDecoder, ResponseMessage, StateMessage, decode_payload
from .metrics import LinkMetrics
from .recording import read_jsonl, record


def replay_file(
    path: str | Path, *, normalize: bool = False, speed: float = 0
) -> list[dict[str, Any]]:
    if not math.isfinite(speed) or speed < 0:
        raise ValueError("speed must be a finite non-negative number")
    source = read_jsonl(path)
    if not source:
        return []
    origin = source[0]["timestamp_ns"] if normalize else 0
    previous_timestamp_ns = source[0]["timestamp_ns"]
    decoder = FrameStreamDecoder()
    metrics = LinkMetrics()
    output: list[dict[str, Any]] = []
    for item in source:
        if speed > 0:
            delay_ns = item["timestamp_ns"] - previous_timestamp_ns
            if delay_ns:
                time.sleep(delay_ns / 1_000_000_000 / speed)
        previous_timestamp_ns = item["timestamp_ns"]
        timestamp_ns = item["timestamp_ns"] - origin
        copied = {**item, "timestamp_ns": timestamp_ns}
        output.append(copied)
        if item["type"] == "tx":
            metrics.note_tx(timestamp_ns, item.get("command_mask"))
        elif item["type"] == "rx":
            payloads, errors = decoder.feed(bytes.fromhex(item["wire_hex"]))
            for error in errors:
                output.append(record("error", timestamp_ns, error=error))
            for payload in payloads:
                metrics.note_rx(timestamp_ns)
                try:
                    message = decode_payload(payload)
                except ValueError as exc:
                    output.append(record("error", timestamp_ns, error=str(exc)))
                    continue
                if isinstance(message, StateMessage):
                    output.append(
                        record(
                            "state",
                            timestamp_ns,
                            message="state",
                            mask=message.mask,
                            status=message.status,
                            safety_version=message.safety_version,
                            safety_mode=message.safety_mode,
                        )
                    )
                elif isinstance(message, ResponseMessage):
                    metrics.note_ack(timestamp_ns, message.mask, message.ack)
                    output.append(
                        record(
                            "state",
                            timestamp_ns,
                            message="response",
                            mask=message.mask,
                            ack=message.ack,
                        )
                    )
    return output
