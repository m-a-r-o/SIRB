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

from tests.test_e2e import HOME, free_port, start_fleet, wait_for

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
    assert await wait_for(lambda: all(v.alt > 9 and v.flight_state == "Flying" for v in core.vehicles.values()), 15)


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

        # leader lands: formation stops and the remaining followers hover in place in GUIDED
        # (not LOITER, which would descend with the throttle stick low or no RC)
        await core.set_mode(1, LAND)
        assert await wait_for(lambda: run.state == "stopped", 30)
        assert run.reason == "leader landed"
        assert await wait_for(lambda: all(core.vehicles[s].mode == GUIDED for s in (2, 3)), 5)
        await asyncio.sleep(2)
        assert all(core.vehicles[s].airborne and core.vehicles[s].alt > 4.5 for s in (2, 3)), {s: (core.vehicles[s].flight_state, core.vehicles[s].alt, core.vehicles[s].mode) for s in (1, 2, 3)}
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
        assert await wait_for(lambda: all(core.vehicles[s].mode == GUIDED for s in (2, 3)), 5)
    finally:
        await teardown(core, task)


@pytest.mark.asyncio
async def test_drag_relocate_one_drone():
    """Dragging a drone on the map: it flies there in GUIDED and goes back to LOITER; the rules hold."""
    core, safety, beh, flight, copters, task = await setup(2)
    try:
        with pytest.raises(ValueError, match="on the ground"):
            await flight.relocate(1, *offset_ll(*HOME, 10, 10), 10)
        await fly_up(core, flight)
        await flight.set_mode({"type": "fleet"}, "LOITER")
        assert await wait_for(lambda: all(v.mode == LOITER for v in core.vehicles.values()), 3)
        tgt = offset_ll(core.vehicles[1].lat, core.vehicles[1].lon, 30, -20)
        r = await flight.relocate(1, *tgt, 14)
        assert r["back_to"] == "LOITER" and 30 < r["distance_m"] < 40
        assert core.vehicles[1].mode == GUIDED and "1" in flight.moves_status()
        assert await wait_for(lambda: core.vehicles[1].mode == LOITER and not flight.moves, 30)
        v = core.vehicles[1]
        assert distance_m(v.lat, v.lon, *tgt) < 1.6 and abs(v.alt - 14) < 1.0
        assert core.vehicles[2].mode == LOITER                     # the other drone was not touched
        # a pilot flip during the move cancels it, and swarmctl does not fight back
        await flight.relocate(2, *offset_ll(core.vehicles[2].lat, core.vehicles[2].lon, 80, 0), None)
        await asyncio.sleep(0.5)
        copters[1].set_mode(STABILIZE)
        assert await wait_for(lambda: not flight.moves, 3)
        await asyncio.sleep(1.0)
        assert copters[1].mode == STABILIZE
        with pytest.raises(ValueError, match="STABILIZE"):
            await flight.relocate(2, *tgt, 10)
        with pytest.raises(ValueError, match="2 km"):
            await flight.relocate(1, *offset_ll(*HOME, 3000, 0), 10)
    finally:
        await teardown(core, task)


@pytest.mark.asyncio
async def test_fence_breach_then_operator_takes_over():
    """As on real ArduCopter (checked in SITL 4.6.3): a breach triggers RTL once, a mode change from
    the ground starts a manual recovery and is obeyed, guided targets outside the fence are refused,
    and the operator can drag the drone back inside."""
    from pymavlink.dialects.v20 import ardupilotmega as mavlink
    core, safety, beh, flight, copters, task = await setup(1)
    try:
        c, v = copters[0], core.vehicles[1]
        await fly_up(core, flight)
        home = v.home
        ring = [offset_ll(*home, n, e) for n, e in [(40, -40), (40, 40), (-40, 40), (-40, -40)]]
        c.mission[1] = [mavlink.MAVLink_mission_item_int_message(1, 1, i, 0, 5001, 0, 0, 4, 0, 0, 0, int(p[0] * 1e7),
                                                                 int(p[1] * 1e7), 0, 1) for i, p in enumerate(ring)]
        core.goto(1, *offset_ll(*home, 70, 0), 10)                 # fence still off: fly out
        assert await wait_for(lambda: distance_m(*home, v.lat, v.lon) > 68, 30)
        c.params["FENCE_ENABLE"] = 1                               # now it is outside: a breach
        assert await wait_for(lambda: v.mode_name == "RTL", 3)
        assert any("fence breached" in t[2] for t in v.texts)
        await asyncio.sleep(1.5)
        assert await core.set_mode(1, LOITER)                      # the operator takes over
        await asyncio.sleep(12)                                    # past the 10 s recovery window, still outside
        assert v.mode_name == "LOITER" and distance_m(*home, v.lat, v.lon) > 40
        tgt = offset_ll(*home, 20, 10)
        r = await flight.relocate(1, *tgt, 12)                     # drag it back inside
        assert r["back_to"] == "LOITER"
        assert await wait_for(lambda: v.mode_name == "LOITER" and not flight.moves, 40)
        assert distance_m(v.lat, v.lon, *tgt) < 1.6 and not c.fence_was_breached
        # a drone dropped from its plan is not "busy": Swarm-tab commands reach it
        v.task, v.task_state, v.excluded = "plan", "executing", "RTL by pilot or failsafe"
        assert flight._busy(v) == ""
        v.task = None
    finally:
        await teardown(core, task)
