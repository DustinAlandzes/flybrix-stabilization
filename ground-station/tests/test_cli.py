import asyncio

from flybrix_ground_station.cli import _run_interactive
from flybrix_ground_station.session import GroundStationSession, SessionConfig
from flybrix_ground_station.transport import FakeTransport


def test_interactive_cli_exits_when_transport_disconnects_without_input():
    async def scenario():
        async def no_input(_prompt):
            await asyncio.Event().wait()
            return ""

        fake = FakeTransport([None])
        session = GroundStationSession(fake, SessionConfig(disarm_burst=1))
        await asyncio.wait_for(
            _run_interactive(session, asyncio.Event(), no_input), timeout=0.5
        )
        assert fake.closed
        assert session.delivery_unknown

    asyncio.run(scenario())
