"""Safety-gated asynchronous Flybrix command session."""

import asyncio
import struct
import time
from collections.abc import Callable
from dataclasses import dataclass, field

from .codec import (
    FrameStreamDecoder,
    ResponseMessage,
    StateMessage,
    build_telemetry_request,
    decode_payload,
    encode_frame,
    encode_serial_rc,
)
from .metrics import LinkMetrics
from .models import (
    SAFETY_ARMED,
    SAFETY_FAILSAFE,
    SAFETY_PROTOCOL_VERSION,
    AttitudeSetpoint,
    SafetyTelemetry,
    SetpointLimits,
)
from .recording import JsonlRecorder, record, wire_record
from .transport import AsyncTransport, TransportDisconnected


@dataclass(frozen=True, slots=True)
class SessionConfig:
    rate_hz: int = 40
    telemetry_timeout_ms: int = 250
    safety_protocol_version: int = SAFETY_PROTOCOL_VERSION
    limits: SetpointLimits = field(default_factory=SetpointLimits)
    disarm_burst: int = 3
    configuration_attempts: int = 3
    resync: bool = True

    def __post_init__(self) -> None:
        if not 20 <= self.rate_hz <= 40:
            raise ValueError("rate_hz must be in 20..40")
        if self.telemetry_timeout_ms <= 0:
            raise ValueError("telemetry timeout must be positive")
        if self.disarm_burst < 1:
            raise ValueError("disarm burst must be positive")
        if self.configuration_attempts < 1:
            raise ValueError("configuration attempts must be positive")


class GroundStationSession:
    def __init__(
        self,
        transport: AsyncTransport,
        config: SessionConfig | None = None,
        *,
        recorder: JsonlRecorder | None = None,
        clock_ns: Callable[[], int] = time.monotonic_ns,
    ) -> None:
        self.transport = transport
        self.config = config or SessionConfig()
        self.recorder = recorder
        self.clock_ns = clock_ns
        self.metrics = LinkMetrics()
        self.decoder = FrameStreamDecoder()
        self.setpoint = AttitudeSetpoint()
        self.telemetry: SafetyTelemetry | None = None
        self.arm_requested = False
        self.latched_disarmed = True
        self.delivery_unknown = False
        self._send_lock = asyncio.Lock()
        self._stopping = False
        self._configuration_acknowledged = False
        self._configuration_ready = asyncio.Event()
        configuration_payload = build_telemetry_request(round(1000 / self.config.rate_hz))
        self._configuration_mask = struct.unpack_from("<I", configuration_payload, 1)[0]
        self._record(
            "metadata",
            self.clock_ns(),
            format="flybrix-jsonl-v1",
            rate_hz=self.config.rate_hz,
        )

    @property
    def telemetry_timeout_ns(self) -> int:
        return self.config.telemetry_timeout_ms * 1_000_000

    def set_attitude(self, setpoint: AttitudeSetpoint) -> None:
        self.setpoint = setpoint.bounded(self.config.limits)

    def arm(self, now_ns: int | None = None) -> None:
        now_ns = self.clock_ns() if now_ns is None else now_ns
        if not self._telemetry_allows_arm(now_ns):
            raise RuntimeError("fresh matching safety telemetry is required before arming")
        if self.setpoint.bounded(self.config.limits).throttle != 0:
            raise RuntimeError("zero throttle is required before arming")
        self.arm_requested = True
        self.latched_disarmed = False
        self._record("action", now_ns, action="arm_requested")

    async def kill(self) -> None:
        now_ns = self.clock_ns()
        self.arm_requested = False
        self.latched_disarmed = True
        self.setpoint = AttitudeSetpoint()
        self._record("action", now_ns, action="kill_latched")
        await self._send_disarm_burst()

    def _telemetry_matches_configuration(self, now_ns: int) -> bool:
        telemetry = self.telemetry
        return bool(
            telemetry
            and telemetry.protocol_version == self.config.safety_protocol_version
            and telemetry.is_fresh(now_ns, self.telemetry_timeout_ns)
        )

    def _telemetry_allows_arm(self, now_ns: int) -> bool:
        telemetry = self.telemetry
        return bool(
            self._telemetry_matches_configuration(now_ns)
            and telemetry
            and telemetry.core_mode != SAFETY_FAILSAFE
        )

    def _update_configuration_ready(self, now_ns: int) -> None:
        if self._configuration_acknowledged and self._telemetry_matches_configuration(now_ns):
            self._configuration_ready.set()

    def command_wire(self, now_ns: int | None = None) -> tuple[bytes, AttitudeSetpoint]:
        now_ns = self.clock_ns() if now_ns is None else now_ns
        telemetry_ok = self._telemetry_allows_arm(now_ns)
        if self.arm_requested and not telemetry_ok:
            # Lost safety telemetry: drop the arm request so recovery cannot re-arm.
            self.arm_requested = False
            self.latched_disarmed = True
            self._record("action", now_ns, action="telemetry_lost_disarm_latched")
        allowed = self.arm_requested and not self.latched_disarmed and telemetry_ok
        output = self.setpoint.bounded(self.config.limits)
        telemetry = self.telemetry
        firmware_armed = bool(
            allowed
            and telemetry
            and telemetry.core_mode == SAFETY_ARMED
            and telemetry.firmware_armed
        )
        if not firmware_armed:
            output = AttitudeSetpoint(output.roll, output.pitch, output.yaw_rate, 0)
        if not allowed:
            output = AttitudeSetpoint()
        wire = encode_serial_rc(
            output,
            self.config.limits,
            enabled=allowed,
            arm=allowed,
            request_ack=True,
            resync=self.config.resync,
        )
        return wire, output

    async def send_command(self, now_ns: int | None = None) -> None:
        now_ns = self.clock_ns() if now_ns is None else now_ns
        wire, output = self.command_wire(now_ns)
        await self._send(
            wire,
            output={
                "roll": output.roll,
                "pitch": output.pitch,
                "yaw_rate": output.yaw_rate,
                "throttle": output.throttle,
            },
        )

    async def _send(self, wire: bytes, **fields: object) -> None:
        async with self._send_lock:
            await self.transport.send(wire)
            timestamp_ns = self.clock_ns()
        payload_frame = wire[1:] if wire.startswith(b"\x00") else wire
        from .codec import decode_frame

        payload = decode_frame(payload_frame)
        mask = struct.unpack_from("<I", payload, 1)[0]
        self.metrics.note_tx(timestamp_ns, mask)
        if self.recorder:
            self.recorder.write(wire_record("tx", timestamp_ns, wire, command_mask=mask, **fields))

    async def _send_disarm_burst(self) -> None:
        wire = encode_serial_rc(
            AttitudeSetpoint(),
            self.config.limits,
            enabled=False,
            arm=False,
            request_ack=False,
            resync=self.config.resync,
        )
        for _ in range(self.config.disarm_burst):
            try:
                await asyncio.wait_for(self._send(wire, disarm=True), timeout=0.25)
            except (TimeoutError, TransportDisconnected):
                self.delivery_unknown = True
                self._record(
                    "error",
                    self.clock_ns(),
                    error="final disarm delivery unknown; firmware receipt-time watchdog applies",
                )
                break

    def handle_bytes(self, chunk: bytes, now_ns: int | None = None) -> list[object]:
        now_ns = self.clock_ns() if now_ns is None else now_ns
        if self.recorder:
            self.recorder.write(wire_record("rx", now_ns, chunk))
        payloads, errors = self.decoder.feed(chunk)
        for error in errors:
            self._record("error", now_ns, error=error)
        messages: list[object] = []
        for payload in payloads:
            self.metrics.note_rx(now_ns)
            try:
                message = decode_payload(payload)
            except ValueError as exc:
                self._record("error", now_ns, error=str(exc))
                continue
            messages.append(message)
            if isinstance(message, StateMessage):
                if (
                    message.status is not None
                    and message.safety_version is not None
                    and message.safety_mode is not None
                ):
                    self.telemetry = SafetyTelemetry(
                        message.safety_version, message.safety_mode, message.status, now_ns
                    )
                    self._update_configuration_ready(now_ns)
                self._record(
                    "state",
                    now_ns,
                    message="state",
                    mask=message.mask,
                    status=message.status,
                    safety_version=message.safety_version,
                    safety_mode=message.safety_mode,
                )
            elif isinstance(message, ResponseMessage):
                self.metrics.note_ack(now_ns, message.mask, message.ack)
                required_ack = self._configuration_mask & ~1
                if (
                    message.mask == self._configuration_mask
                    and message.ack & required_ack == required_ack
                ):
                    self._configuration_acknowledged = True
                    self._update_configuration_ready(now_ns)
                self._record(
                    "state", now_ns, message="response", mask=message.mask, ack=message.ack
                )
        return messages

    async def _kill_watch(self, kill_event: asyncio.Event) -> None:
        await kill_event.wait()
        await self.kill()

    async def _receive_loop(self) -> None:
        while not self._stopping:
            chunk = await self.transport.recv()
            if chunk:
                self.handle_bytes(chunk)

    async def _command_loop(self) -> None:
        period = 1 / self.config.rate_hz
        while not self._stopping:
            await self.send_command()
            await asyncio.sleep(period)

    async def _configure(
        self, lifecycle_tasks: set[asyncio.Task[None]]
    ) -> bool:
        payload = build_telemetry_request(round(1000 / self.config.rate_hz))
        request = encode_frame(payload, resync=self.config.resync)
        timeout = self.config.telemetry_timeout_ms / 1000
        for _ in range(self.config.configuration_attempts):
            await self._send(request, configuration=True)
            ready_task = asyncio.create_task(self._configuration_ready.wait())
            done, _ = await asyncio.wait(
                lifecycle_tasks | {ready_task},
                timeout=timeout,
                return_when=asyncio.FIRST_COMPLETED,
            )
            if ready_task in done:
                return True
            ready_task.cancel()
            await asyncio.gather(ready_task, return_exceptions=True)
            completed = done & lifecycle_tasks
            if completed:
                for task in completed:
                    exception = task.exception()
                    if exception:
                        raise exception
                return False
        raise TransportDisconnected(
            "telemetry configuration was not acknowledged with fresh matching telemetry"
        )

    async def run(self, kill_event: asyncio.Event) -> None:
        tasks: set[asyncio.Task[None]] = set()
        try:
            await self.transport.connect()
            tasks = {
                asyncio.create_task(self._receive_loop()),
                asyncio.create_task(self._kill_watch(kill_event)),
            }
            if not await self._configure(tasks):
                return
            tasks.add(asyncio.create_task(self._command_loop()))
            done, _ = await asyncio.wait(tasks, return_when=asyncio.FIRST_COMPLETED)
            for task in done:
                exception = task.exception()
                if exception:
                    raise exception
        except TransportDisconnected as exc:
            self.delivery_unknown = True
            self._record("error", self.clock_ns(), error=f"transport disconnected: {exc}")
        finally:
            self._stopping = True
            for task in tasks:
                task.cancel()
            await asyncio.gather(*tasks, return_exceptions=True)
            await self.shutdown()

    async def shutdown(self) -> None:
        self.arm_requested = False
        self.latched_disarmed = True
        await self._send_disarm_burst()
        await self.transport.close()

    def _record(self, kind: str, timestamp_ns: int, **fields: object) -> None:
        if self.recorder:
            self.recorder.write(record(kind, timestamp_ns, **fields))
