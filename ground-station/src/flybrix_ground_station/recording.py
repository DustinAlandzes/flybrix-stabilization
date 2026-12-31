"""Canonical JSONL event recording."""

import json
from collections.abc import Iterable
from dataclasses import dataclass
from pathlib import Path
from typing import IO, Any

RECORD_TYPES = {"metadata", "tx", "rx", "state", "action", "error"}


def canonical_json(value: dict[str, Any]) -> str:
    return json.dumps(value, sort_keys=True, separators=(",", ":"), ensure_ascii=True)


def record(kind: str, timestamp_ns: int, **fields: Any) -> dict[str, Any]:
    if kind not in RECORD_TYPES:
        raise ValueError(f"unknown record type {kind}")
    if timestamp_ns < 0:
        raise ValueError("timestamp_ns must be non-negative")
    return {"type": kind, "timestamp_ns": timestamp_ns, **fields}


def wire_record(kind: str, timestamp_ns: int, wire: bytes, **fields: Any) -> dict[str, Any]:
    if kind not in {"tx", "rx"}:
        raise ValueError("wire records must be tx or rx")
    return record(kind, timestamp_ns, wire_hex=wire.hex(), **fields)


@dataclass(slots=True)
class JsonlRecorder:
    stream: IO[str]
    _last_ns: int = -1

    def write(self, item: dict[str, Any]) -> None:
        timestamp = item.get("timestamp_ns")
        if not isinstance(timestamp, int) or timestamp < self._last_ns:
            raise ValueError("records must have monotonic integer timestamp_ns")
        if item.get("type") not in RECORD_TYPES:
            raise ValueError("unknown record type")
        self._last_ns = timestamp
        self.stream.write(canonical_json(item) + "\n")
        self.stream.flush()


def read_jsonl(path: str | Path) -> list[dict[str, Any]]:
    result: list[dict[str, Any]] = []
    previous = -1
    with Path(path).open(encoding="utf-8") as stream:
        for number, line in enumerate(stream, 1):
            if not line.strip():
                continue
            item = json.loads(line)
            if item.get("type") not in RECORD_TYPES:
                raise ValueError(f"line {number}: unknown record type")
            timestamp = item.get("timestamp_ns")
            if not isinstance(timestamp, int) or timestamp < previous:
                raise ValueError(f"line {number}: timestamps are not monotonic")
            if item["type"] in {"tx", "rx"}:
                try:
                    bytes.fromhex(item["wire_hex"])
                except (KeyError, ValueError) as exc:
                    raise ValueError(f"line {number}: invalid wire bytes") from exc
            previous = timestamp
            result.append(item)
    return result


def write_jsonl(items: Iterable[dict[str, Any]], stream: IO[str]) -> None:
    recorder = JsonlRecorder(stream)
    for item in items:
        recorder.write(item)
