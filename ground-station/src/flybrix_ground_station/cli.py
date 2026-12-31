"""Command-line entry point for local Flybrix links and offline records."""

import argparse
import asyncio
import json
import sys
from pathlib import Path

from .metrics import metrics_from_records
from .models import AttitudeSetpoint
from .recording import JsonlRecorder, canonical_json, read_jsonl
from .replay import replay_file
from .session import GroundStationSession, SessionConfig
from .transport import BleTransport, SerialTransport


def _parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(prog="flybrix-ground-station")
    commands = parser.add_subparsers(dest="command", required=True)

    replay = commands.add_parser("replay", help="replay a JSONL capture offline")
    replay.add_argument("path", type=Path)
    replay.add_argument("--speed", type=float, default=0)
    replay.add_argument("--normalize", action="store_true")

    analyze = commands.add_parser("analyze", help="report observed link metrics")
    analyze.add_argument("path", type=Path)

    link = commands.add_parser("link", help="open a local serial or BLE link")
    choice = link.add_mutually_exclusive_group(required=True)
    choice.add_argument("--serial")
    choice.add_argument("--ble")
    link.add_argument("--rate", type=int, default=40)
    link.add_argument("--log", type=Path, help="write canonical JSONL link records")
    link.add_argument("--service-uuid")
    link.add_argument("--rx-uuid")
    link.add_argument("--tx-uuid")
    return parser


async def _link(args: argparse.Namespace) -> None:
    if args.serial:
        transport = SerialTransport(args.serial)
    else:
        kwargs = {
            name: value
            for name, value in {
                "service_uuid": args.service_uuid,
                "rx_uuid": args.rx_uuid,
                "tx_uuid": args.tx_uuid,
            }.items()
            if value
        }
        transport = BleTransport(args.ble, **kwargs)
    log_stream = args.log.open("w", encoding="utf-8") if args.log else None
    recorder = JsonlRecorder(log_stream) if log_stream else None
    session = GroundStationSession(
        transport, SessionConfig(rate_hz=args.rate), recorder=recorder
    )
    kill_event = asyncio.Event()
    run_task = asyncio.create_task(session.run(kill_event))
    print("Commands: arm | set ROLL PITCH YAW_RATE THROTTLE | kill", file=sys.stderr)
    try:
        while not run_task.done():
            line = (await asyncio.to_thread(input, "flybrix> ")).strip().split()
            if not line:
                continue
            if line == ["arm"]:
                try:
                    session.arm()
                except RuntimeError as exc:
                    print(str(exc), file=sys.stderr)
            elif line[0] == "set" and len(line) == 5:
                try:
                    session.set_attitude(AttitudeSetpoint(*(int(value) for value in line[1:])))
                except ValueError:
                    print("set values must be integer counts", file=sys.stderr)
            elif line == ["kill"]:
                kill_event.set()
                break
            else:
                print("Commands: arm | set ROLL PITCH YAW_RATE THROTTLE | kill", file=sys.stderr)
    finally:
        if not kill_event.is_set():
            kill_event.set()
        try:
            await run_task
        finally:
            if log_stream:
                log_stream.close()


def main(argv: list[str] | None = None) -> int:
    args = _parser().parse_args(argv)
    if args.command == "replay":
        if args.speed < 0:
            raise SystemExit("--speed must be non-negative")
        # speed 0 is virtual time: no sleeps, live imports, adapters, sockets, or devices.
        for item in replay_file(args.path, normalize=args.normalize):
            print(canonical_json(item))
        return 0
    if args.command == "analyze":
        report = metrics_from_records(read_jsonl(args.path)).report()
        print(json.dumps(report, indent=2, sort_keys=True))
        return 0
    asyncio.run(_link(args))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
