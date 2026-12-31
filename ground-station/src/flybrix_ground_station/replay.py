"""Deterministic virtual-clock replay through the production decoder and metrics."""

from pathlib import Path
from typing import Any

from .codec import FrameStreamDecoder, ResponseMessage, StateMessage, decode_payload
from .metrics import LinkMetrics
from .recording import read_jsonl, record


def replay_file(path: str | Path, *, normalize: bool = False) -> list[dict[str, Any]]:
    source = read_jsonl(path)
    if not source:
        return []
    origin = source[0]["timestamp_ns"] if normalize else 0
    decoder = FrameStreamDecoder()
    metrics = LinkMetrics()
    output: list[dict[str, Any]] = []
    for item in source:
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
