import asyncio

import pytest

from flybrix_ground_station.transport import (
    AsyncTransport,
    FakeTransport,
    ReplayTransport,
    TransportDisconnected,
)


def test_fake_fragment_drop_error_and_disconnect_are_deterministic():
    async def scenario():
        fake = FakeTransport.fragmented(b"abcdef", [1, 2])
        assert isinstance(fake, AsyncTransport)
        await fake.connect()
        assert [await fake.recv(), await fake.recv(), await fake.recv()] == [b"a", b"bc", b"def"]
        fake.disconnect()
        with pytest.raises(TransportDisconnected):
            await fake.recv()

        dropped = FakeTransport([b"a", b"drop", b"c"], drop_incoming=[1], fail_send_at=1)
        await dropped.connect()
        assert await dropped.recv() == b"a"
        assert await dropped.recv() == b"c"
        await dropped.send(b"first")
        with pytest.raises(TransportDisconnected):
            await dropped.send(b"second")

    asyncio.run(scenario())


def test_replay_speed_zero_uses_virtual_clock_without_sleep():
    async def scenario():
        replay = ReplayTransport([(10, b"a"), (25, b"b")], speed=0)
        await replay.connect()
        assert await replay.recv() == b"a"
        assert replay.now_ns == 10
        assert await replay.recv() == b"b"
        assert replay.now_ns == 25
        with pytest.raises(TransportDisconnected):
            await replay.recv()

    asyncio.run(scenario())
