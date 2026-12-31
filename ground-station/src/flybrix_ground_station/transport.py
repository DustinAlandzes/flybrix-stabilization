"""One asynchronous contract for live and offline Flybrix transports."""

import asyncio
from collections import deque
from collections.abc import Iterable
from typing import Protocol, runtime_checkable

NUS_SERVICE_UUID = "6e400001-b5a3-f393-e0a9-e50e24dcca9e"
NUS_RX_UUID = "6e400002-b5a3-f393-e0a9-e50e24dcca9e"
NUS_TX_UUID = "6e400003-b5a3-f393-e0a9-e50e24dcca9e"


class TransportDisconnected(ConnectionError):
    """The local link closed or failed."""


@runtime_checkable
class AsyncTransport(Protocol):
    async def connect(self) -> None: ...

    async def send(self, wire: bytes) -> None: ...

    async def recv(self) -> bytes: ...

    async def close(self) -> None: ...


class SerialTransport:
    """pyserial transport. pyserial is imported only when connecting."""

    def __init__(self, port: str, baudrate: int = 57600) -> None:
        self.port = port
        self.baudrate = baudrate
        self._serial = None

    async def connect(self) -> None:
        import serial  # Lazy: replay never imports or opens pyserial.

        self._serial = await asyncio.to_thread(
            serial.Serial, self.port, self.baudrate, timeout=0.1, write_timeout=0.5
        )

    async def send(self, wire: bytes) -> None:
        if self._serial is None:
            raise TransportDisconnected("serial transport is not connected")
        try:
            await asyncio.to_thread(self._serial.write, wire)
        except Exception as exc:
            raise TransportDisconnected(str(exc)) from exc

    async def recv(self) -> bytes:
        if self._serial is None:
            raise TransportDisconnected("serial transport is not connected")
        try:
            chunk = await asyncio.to_thread(self._serial.read, 1000)
        except Exception as exc:
            raise TransportDisconnected(str(exc)) from exc
        return bytes(chunk)

    async def close(self) -> None:
        if self._serial is not None:
            await asyncio.to_thread(self._serial.close)
            self._serial = None


class BleTransport:
    """Nordic UART Service transport. bleak is imported only when connecting."""

    def __init__(
        self,
        address: str,
        *,
        service_uuid: str = NUS_SERVICE_UUID,
        rx_uuid: str = NUS_RX_UUID,
        tx_uuid: str = NUS_TX_UUID,
    ) -> None:
        self.address = address
        self.service_uuid = service_uuid
        self.rx_uuid = rx_uuid
        self.tx_uuid = tx_uuid
        self._client = None
        self._incoming: asyncio.Queue[bytes | None] = asyncio.Queue()

    async def connect(self) -> None:
        from bleak import BleakClient  # Lazy: replay never touches a BLE adapter.

        self._client = BleakClient(self.address, disconnected_callback=self._disconnected)
        await self._client.connect()
        services = self._client.services
        if services.get_service(self.service_uuid) is None:
            await self._client.disconnect()
            self._client = None
            raise TransportDisconnected("Nordic UART service not found")
        await self._client.start_notify(self.tx_uuid, self._notified)

    def _notified(self, _sender: object, data: bytearray) -> None:
        self._incoming.put_nowait(bytes(data))

    def _disconnected(self, _client: object) -> None:
        self._incoming.put_nowait(None)

    async def send(self, wire: bytes) -> None:
        if self._client is None or not self._client.is_connected:
            raise TransportDisconnected("BLE transport is not connected")
        try:
            await self._client.write_gatt_char(self.rx_uuid, wire, response=False)
        except Exception as exc:
            raise TransportDisconnected(str(exc)) from exc

    async def recv(self) -> bytes:
        chunk = await self._incoming.get()
        if chunk is None:
            raise TransportDisconnected("BLE transport disconnected")
        return chunk

    async def close(self) -> None:
        if self._client is not None:
            if self._client.is_connected:
                await self._client.stop_notify(self.tx_uuid)
                await self._client.disconnect()
            self._client = None


class FakeTransport:
    """Deterministic transport with explicit fragments, drops, failures, and disconnects."""

    def __init__(
        self,
        incoming: Iterable[bytes | None] = (),
        *,
        drop_incoming: Iterable[int] = (),
        fail_send_at: int | None = None,
    ) -> None:
        dropped = set(drop_incoming)
        self._incoming: asyncio.Queue[bytes | None] = asyncio.Queue()
        for index, chunk in enumerate(incoming):
            if index not in dropped:
                self._incoming.put_nowait(chunk)
        self.fail_send_at = fail_send_at
        self.sent: list[bytes] = []
        self.connected = False
        self.closed = False

    @classmethod
    def fragmented(cls, wire: bytes, sizes: Iterable[int]) -> "FakeTransport":
        chunks: list[bytes] = []
        offset = 0
        for size in sizes:
            chunks.append(wire[offset : offset + size])
            offset += size
        if offset < len(wire):
            chunks.append(wire[offset:])
        return cls(chunks)

    async def connect(self) -> None:
        self.connected = True
        self.closed = False

    async def send(self, wire: bytes) -> None:
        if not self.connected or self.closed:
            raise TransportDisconnected("fake transport is disconnected")
        if self.fail_send_at is not None and len(self.sent) == self.fail_send_at:
            raise TransportDisconnected("deterministic send failure")
        self.sent.append(bytes(wire))

    async def recv(self) -> bytes:
        if not self.connected or self.closed:
            raise TransportDisconnected("fake transport is disconnected")
        chunk = await self._incoming.get()
        if chunk is None:
            self.connected = False
            raise TransportDisconnected("deterministic remote disconnect")
        return chunk

    def feed(self, chunk: bytes) -> None:
        self._incoming.put_nowait(bytes(chunk))

    def disconnect(self) -> None:
        self._incoming.put_nowait(None)

    async def close(self) -> None:
        self.closed = True
        self.connected = False


class ReplayTransport:
    """Recorded receive chunks driven by virtual time, with no hardware imports."""

    def __init__(self, events: Iterable[tuple[int, bytes]], speed: float = 0) -> None:
        if speed < 0:
            raise ValueError("replay speed must be non-negative")
        self.events = deque(events)
        self.speed = speed
        self.sent: list[bytes] = []
        self.now_ns = 0
        self.connected = False

    async def connect(self) -> None:
        self.connected = True

    async def send(self, wire: bytes) -> None:
        if not self.connected:
            raise TransportDisconnected("replay transport is disconnected")
        self.sent.append(bytes(wire))

    async def recv(self) -> bytes:
        if not self.connected or not self.events:
            raise TransportDisconnected("replay complete")
        timestamp_ns, wire = self.events.popleft()
        delay_ns = max(0, timestamp_ns - self.now_ns)
        if self.speed and delay_ns:
            await asyncio.sleep(delay_ns / 1_000_000_000 / self.speed)
        self.now_ns = timestamp_ns
        return wire

    async def close(self) -> None:
        self.connected = False
