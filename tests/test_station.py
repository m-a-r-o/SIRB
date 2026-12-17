"""Station telemetry, launch guards and bounded simulator output."""
import asyncio
import io
import time
from types import SimpleNamespace
from unittest.mock import AsyncMock

import pytest

from swarmctl.core import Core
from swarmctl.flight import Flight
from swarmctl.server import Server
from swarmctl.sim_manager import _capture_sitl_log


def setup_station(tmp_path):
    core = Core(tmp_path)
    v = core._vehicle(1)
    v.last_heartbeat = v.last_heard = time.monotonic()
    v.landed_state = 1
    v.prearm_ok = True
    v.landed_time = v.prearm_time = v.last_heard
    core.set_mode = AsyncMock(return_value=True)
    core.arm = AsyncMock(return_value=True)
    core.takeoff = AsyncMock(return_value=True)
    return Flight(core, SimpleNamespace(run_of=lambda _: None)), v


def gps(c, v, fix=3):
    c._handle(v, SimpleNamespace(lat=420000000, lon=-710000000, fix_type=fix,
                                satellites_visible=14), "GPS_RAW_INT")


def position(c, v, valid=True):
    c._handle(v, SimpleNamespace(time_boot_ms=100, lat=420000010 if valid else 0,
                                lon=-710000000 if valid else 0, relative_alt=0,
                                alt=0, vx=0, vy=0, vz=0, hdg=0), "GLOBAL_POSITION_INT")


@pytest.mark.asyncio
async def test_position_recovery_and_loss(tmp_path):
    flight, v = setup_station(tmp_path)
    c = flight.core

    async def blocked(reason):
        assert reason in (await flight.takeoff({"type": "fleet"}, 10))["skipped"][1]
        c.set_mode.assert_not_awaited()
        c.arm.assert_not_awaited()
        c.takeoff.assert_not_awaited()

    assert v.to_dict()["connected"]
    await blocked("GPS updates")
    gps(c, v, 1)
    assert v.sats == 14 and v.to_dict()["raw_position"] is None
    await blocked("3D GPS fix")
    gps(c, v)
    assert v.to_dict()["raw_position"] == (42, -71) and v.lat is None
    await blocked("autopilot position")
    position(c, v)
    assert not flight.takeoff_problem(v)
    v.pos_time -= 4
    await blocked("stale")
    position(c, v, False)
    await blocked("autopilot position")
    position(c, v)
    v.gps_time -= 6
    assert v.to_dict()["raw_position"] is None
    await blocked("GPS updates")
    gps(c, v)
    v.prearm_ok = False
    await blocked("pre-arm")
    v.last_heartbeat -= 6
    await blocked("heartbeat")


@pytest.mark.asyncio
async def test_position_loss_during_arm_cancels_climb(tmp_path):
    flight, v = setup_station(tmp_path)
    c = flight.core
    gps(c, v)
    position(c, v)

    async def arm(*args):
        v.gps_time -= 10
        return True

    c.arm.side_effect = arm
    result = await flight.takeoff({"type": "fleet"}, 10)
    assert "cancelled" in result["result"][1]
    c.takeoff.assert_not_awaited()


@pytest.mark.asyncio
async def test_mixed_takeoff_rejected(tmp_path):
    flight, _ = setup_station(tmp_path)
    flight.core._vehicle(2)
    srv = SimpleNamespace(core=flight.core, flight=flight, tasks=None, safety=None,
                          sim=SimpleNamespace(sysids=[2]))
    with pytest.raises(ValueError, match="separately"):
        await Server.dispatch(srv, {"op": "takeoff", "scope": {"type": "fleet"}})
    flight.core.set_mode.assert_not_awaited()


def test_bounded_sitl_console(tmp_path):
    path = tmp_path / "sitl.log"
    _capture_sitl_log(io.BytesIO(b"x" * 4096 + b"PANIC"), path, limit=128)
    assert path.stat().st_size <= 128
    assert path.read_bytes().endswith(b"PANIC")


def test_independent_track_and_heading(tmp_path):
    flight, v = setup_station(tmp_path)
    c = flight.core
    position(c, v)
    m = SimpleNamespace(lat=420000000, lon=-710000000, fix_type=3,
                        satellites_visible=14, vel=180, cog=9000)
    c._handle(v, m, "GPS_RAW_INT")
    data = v.to_dict()
    assert data["heading_valid"] and data["heading"] == 0 and data["gps_track"] == 90
    v.gps_time -= 3
    assert v.to_dict()["gps_track"] is None
    for m.vel, m.cog in [(0, 9000), (49, 9000), (65535, 9000), (180, 65535)]:
        c._handle(v, m, "GPS_RAW_INT")
        assert v.to_dict()["gps_track"] is None


@pytest.mark.asyncio
async def test_land_interrupts_pending_takeoff(tmp_path):
    flight, v = setup_station(tmp_path)
    c = flight.core
    gps(c, v)
    position(c, v)
    started = asyncio.Event()

    async def slow_mode(*args):
        started.set()
        await asyncio.sleep(10)

    c.set_mode.side_effect = slow_mode
    scope = {"type": "drones", "ids": [1]}
    request = asyncio.create_task(flight.takeoff(scope, 10))
    await asyncio.wait_for(started.wait(), 2)
    srv = SimpleNamespace(core=c, safety=SimpleNamespace(land=AsyncMock()), tasks=None, flight=flight)
    await Server.dispatch(srv, {"op": "land", "scope": scope})
    result = await asyncio.wait_for(request, 2)
    assert "interrupted" in result["result"][1]
    c.arm.assert_not_awaited()
    c.takeoff.assert_not_awaited()
    assert not flight.taking_off


@pytest.mark.asyncio
async def test_landed_state_and_uncertainty(tmp_path):
    flight, v = setup_station(tmp_path)
    c = flight.core
    gps(c, v)
    position(c, v)
    v.alt = 2.0
    assert v.flight_state == "Grounded" and not v.airborne and not v.trail
    v.armed = True
    assert v.flight_state == "Armed" and not v.airborne
    for code, state in [(3, "Taking off"), (2, "Flying"), (4, "Landing")]:
        c._handle(v, SimpleNamespace(landed_state=code), "EXTENDED_SYS_STATE")
        assert v.flight_state == state and v.airborne
        assert flight.takeoff_problem(v)
    v.armed = False
    assert v.flight_state == "State unknown" and not v.grounded
    await flight.takeoff({"type": "fleet"}, 10)
    c.set_mode.assert_not_awaited()
    v.armed = True
    v.landed_state = 1
    v.landed_time -= 5
    assert not v.grounded and not v.airborne
    await flight.disarm({"type": "fleet"})
    c.arm.assert_not_awaited()
    v.last_heard -= 6
    assert v.flight_state == "Disconnected"
    v.last_heard = time.monotonic()
    assert v.flight_state == "State unknown"
    c._handle(v, SimpleNamespace(landed_state=1), "EXTENDED_SYS_STATE")
    assert v.flight_state == "Armed"
    v.armed = False
    v.prearm_time -= 6
    assert "pre-arm" in v.launch_problem()


@pytest.mark.asyncio
async def test_message_window_and_accuracy(tmp_path):
    flight, v = setup_station(tmp_path)
    c = flight.core
    c._handle(v, SimpleNamespace(lat=420000000, lon=-710000000, fix_type=3,
                                satellites_visible=7, h_acc=2300), "GPS_RAW_INT")
    assert v.to_dict()["accuracy_m"] == 2.3
    v.gps_time -= 7
    assert v.to_dict()["accuracy_m"] is None
    v.prearm_ok = False
    for i in range(55):
        c._handle(v, SimpleNamespace(text=f"PreArm: issue {i}", severity=2), "STATUSTEXT")
    assert v.to_dict()["prearm_reason"] == "PreArm: issue 54"
    srv = SimpleNamespace(core=c, flight=flight, tasks=None, safety=None)
    messages = await Server.dispatch(srv, {"op":"vehicle_messages", "sysid":1})
    assert len(messages) == 50 and messages[0]["text"] == "PreArm: issue 54"
    c._vehicle(2)
    assert not await Server.dispatch(srv, {"op":"vehicle_messages", "sysid":2})
