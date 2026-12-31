import asyncio

import pytest

from flybrix_ground_station.cli import _link, _parser, _run_interactive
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


def test_ble_link_is_fail_closed_without_explicit_unverified_override():
    args = _parser().parse_args(["link", "--ble", "AA:BB:CC:DD:EE:FF"])
    with pytest.raises(SystemExit, match="disabled by default"):
        asyncio.run(_link(args))

    allowed = _parser().parse_args(
        ["link", "--ble", "AA:BB:CC:DD:EE:FF", "--allow-unverified-ble"]
    )
    assert allowed.allow_unverified_ble
