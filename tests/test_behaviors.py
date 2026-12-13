"""Hands-on flight and behaviors against the fake fleet: take off, Fly here,
the ground-driven Formation (Mission Planner style) and onboard FOLLOW mode,
including Pause/Resume, a pilot taking a follower over and the leader landing."""
import asyncio
import tempfile

import pytest

from swarmctl.behaviors import BehaviorEngine
from swarmctl.core import Core
from swarmctl.flight import Flight
from swarmctl.geo import distance_m, offset_ll
from swarmctl.safety import Safety
from swarmctl.vehicle import FOLLOW, GUIDED, LAND, LOITER

STABILIZE = 0

from test_e2e import HOME, free_port, start_fleet, wait_for

FORMATION = "Formation (ground-driven)"
ONBOARD = "Follow (onboard FOLLOW mode)"
SLOTS = {2: (-8, -8, 0), 3: (8, -8, 0), 4: (0, -16, 2)}     # V behind the leader


def slot_error(core, run_targets, s):
    v = core.vehicles[s]
    t = run_targets.get(s)
    return distance_m(v.lat, v.lon, t[0], t[1]) if t else 1e9


async def setup(n=4):
    port = free_port()
    core = Core(tempfile.mkdtemp())
    core.add_udp(port, "127.0.0.1", name="WiFi")
    safety = Safety(core)
    beh = BehaviorEngine(core, safety)
    flight = Flight(core, beh)
    await core.start()
    copters, task = await start_fleet(n, [port], 1.0)
    assert await wait_for(lambda: len(core.vehicles) == n and all(v.lat for v in core.vehicles.values()), 10)
    await asyncio.sleep(1.0)
    return core, safety, beh, flight, copters, task


async def teardown(core, task):
    task.cancel()
    await core.stop()


async def fly_up(core, flight):
    r = await flight.takeoff({"type": "fleet"}, 10, stagger=0.2)
    assert all(x == "ok" for x in r["result"].values()), r
    assert await wait_for(lambda: all(v.alt > 9 for v in core.vehicles.values()), 15)


@pytest.mark.asyncio
async def test_takeoff_fly_here_and_formation():
    core, safety, beh, flight, copters, task = await setup()
    try:
        await fly_up(core, flight)

        # refused: slots too close together
        bad = await beh.start(FORMATION, {}, 1, [2, 3], {2: (1, 0, 0), 3: (8, 0, 0)})
        assert not bad["started"] and any("apart" in p for p in bad["problems"])

        r = await beh.start(FORMATION, {"catch_up": 5}, 1, [2, 3, 4], SLOTS)
        assert r["started"], r
        run = beh.runs[r["id"]]
        assert all(core.vehicles[s].mode == GUIDED for s in (2, 3, 4))

        # fly the leader 120 m north-east; followers must keep their slots on the way
        dest = offset_ll(*HOME, -150, 60)
        await flight.fly_to({"type": "drones", "ids": [1]}, *dest)
        await asyncio.sleep(4)
        assert core.vehicles[1].groundspeed > 0 or core.vehicles[1].vx != 0
        assert await wait_for(lambda: distance_m(core.vehicles[1].lat, core.vehicles[1].lon, *dest) < 3, 40)
        assert await wait_for(lambda: all(slot_error(core, run.targets, s) < 2.5 for s in (2, 3, 4)), 10), \
            {s: slot_error(core, run.targets, s) for s in (2, 3, 4)}

        # Pause one follower: it holds in LOITER and is left alone; Resume puts it back in GUIDED
        await safety.pause({"type": "drones", "ids": [3]})
        assert core.vehicles[3].mode == LOITER
        assert [f.sysid for f in run.followers] == [2, 4]
        res = await safety.resume({"type": "drones", "ids": [3]})
        assert res["resumed"] == [3] and core.vehicles[3].mode == GUIDED
        assert 3 in [f.sysid for f in run.followers]

        # the pilot takes drone 4 over (mode switch on its RC): it is dropped, the others carry on
        copters[3].set_mode(STABILIZE)
        assert await wait_for(lambda: 4 in run.dropped, 5)
        assert run.state == "running"

        # leader lands: formation stops and the remaining followers hold in LOITER
        await core.set_mode(1, LAND)
        assert await wait_for(lambda: run.state == "stopped", 30)
        assert run.reason == "leader landed"
        assert await wait_for(lambda: all(core.vehicles[s].mode == LOITER for s in (2, 3)), 5)
    finally:
        await teardown(core, task)


@pytest.mark.asyncio
async def test_onboard_follow():
    core, safety, beh, flight, copters, task = await setup(3)
    try:
        await fly_up(core, flight)
        r = await beh.start(ONBOARD, {}, 1, [2, 3], {2: (-10, -5, 0), 3: (10, -5, 0)})
        assert r["started"], r
        run = beh.runs[r["id"]]
        assert all(core.vehicles[s].mode == FOLLOW for s in (2, 3))
        assert copters[1].params["FOLL_SYSID"] == 1 and copters[1].params["FOLL_OFS_Y"] == -10
        assert core.relays[1] == {2, 3}
        dest = offset_ll(*HOME, -170, 40)
        await flight.fly_to({"type": "drones", "ids": [1]}, *dest)
        assert await wait_for(lambda: distance_m(core.vehicles[1].lat, core.vehicles[1].lon, *dest) < 3, 40)
        assert await wait_for(lambda: all(slot_error(core, run.targets, s) < 3 for s in (2, 3)), 10), \
            {s: slot_error(core, run.targets, s) for s in (2, 3)}
        await beh.stop(run.id)
        assert 1 not in core.relays
        assert await wait_for(lambda: all(core.vehicles[s].mode == LOITER for s in (2, 3)), 5)
    finally:
        await teardown(core, task)
