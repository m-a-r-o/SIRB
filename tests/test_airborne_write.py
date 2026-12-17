"""Writing a mission to a drone that is already flying (Mission Planner style), and per-cell battery."""
import pytest

from swarmctl.vehicle import AUTO, GUIDED, Vehicle, estimate_cells
from tests.test_e2e import wait_for
from tests.test_launch import req, setup


@pytest.mark.asyncio
async def test_write_and_start_mission_in_the_air():
    core, tasks, copters, sim = await setup(1)
    try:
        v = core.vehicles[1]
        assert await wait_for(lambda: not v.launch_problem(), 20), v.launch_problem()
        assert await core.set_mode(1, GUIDED) and await core.arm(1, True)
        assert await core.takeoff(1, 10)
        assert await wait_for(lambda: v.flight_state == "Flying" and v.alt > 5, 20), v.flight_state

        L = tasks.plan(**req([1]))
        assert (await tasks.upload(L.id)) == {1: "ok"}, tasks.upload_status(L.id)
        assert L.status == "uploaded"

        # flying a mission in AUTO: writing would change what it is flying right now
        v.mode = AUTO
        assert "AUTO" in tasks.airborne_write_problem(L, v)
        v.mode = GUIDED
        assert tasks.airborne_write_problem(L, v) == ""

        # Launch on a flying drone: no arming, it switches to AUTO and flies from item 1
        assert tasks.start_problem(v) == ""
        await tasks.launch(L.id)
        assert await wait_for(lambda: v.mode == AUTO and v.mission_seq >= 2, 20), (v.mode_name, v.mission_seq, v.excluded)
        assert not v.excluded and v.armed
    finally:
        sim.cancel()
        await core.stop()


def test_cell_count_estimate():
    v = Vehicle(sysid=1)
    cases = [(12.6, 3), (11.1, 3), (16.8, 4), (14.8, 4), (17.4, 4), (25.2, 6), (22.2, 6), (8.4, 2), (4.2, 1)]
    for volts, cells in cases:
        v.voltage, v.cells = volts, estimate_cells(volts)
        assert v.cells == cells, (volts, v.cells)
        assert 3.5 <= v.to_dict()["cell_v"] <= 4.35


@pytest.mark.asyncio
async def test_drone_fence_is_left_alone_and_plan_area_does_not_fence():
    """swarmctl writes no geofence and touches no FENCE_* parameter. Outside the plan area, a paused
    drone can be dragged anywhere; only the drone's own fence (set in Mission Planner) applies."""
    from swarmctl.behaviors import BehaviorEngine
    from swarmctl.flight import Flight
    from swarmctl.geo import distance_m, offset_ll
    core, tasks, copters, sim = await setup(1, speedup=3)
    try:
        c, v = copters[0], core.vehicles[1]
        own = {"FENCE_ENABLE": 0.0, "FENCE_TYPE": 3.0, "FENCE_ACTION": 1.0, "FENCE_RADIUS": 300.0}
        c.params.update(own)
        flight = Flight(core, BehaviorEngine(core, tasks.safety))
        L = tasks.plan(**req([1]))
        assert (await tasks.upload(L.id)) == {1: "ok"}
        assert all(c.params[k] == x for k, x in own.items()) and not c.mission.get(1)
        await tasks.launch(L.id)                         # the real flow: launch, pause, drag
        assert await wait_for(lambda: v.flight_state == "Flying" and v.alt > 8, 40), (v.flight_state, v.alt)
        await tasks.safety.pause({"type": "drones", "ids": [1]})
        assert await wait_for(lambda: v.paused, 5)
        out = offset_ll(*v.home, -80, 0)                 # well outside the plan area (it lies to the north)
        await flight.relocate(1, *out, 10)
        assert await wait_for(lambda: distance_m(v.lat, v.lon, *out) < 2, 60), distance_m(v.lat, v.lon, *out)
        assert v.mode_name != "RTL" and not c.fence_was_breached
        assert all(c.params[k] == x for k, x in own.items())
    finally:
        sim.cancel()
        await core.stop()
