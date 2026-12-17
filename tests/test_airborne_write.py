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
        # a fence that the drone is outside of would trigger RTL as soon as it is enabled
        fence = L.fences[1]
        L.fences[1] = dict(fence, exclusions=[[(v.lat - 1e-3, v.lon - 1e-3), (v.lat - 1e-3, v.lon + 1e-3),
                                               (v.lat + 1e-3, v.lon + 1e-3), (v.lat + 1e-3, v.lon - 1e-3)]])
        assert "fence" in tasks.airborne_write_problem(L, v)
        L.fences[1] = fence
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
async def test_geofence_switch_lets_a_drone_leave_its_area():
    from swarmctl.behaviors import BehaviorEngine
    from swarmctl.flight import Flight, _outside_fence
    from swarmctl.geo import distance_m, offset_ll
    core, tasks, copters, sim = await setup(1, speedup=3)
    try:
        c, v = copters[0], core.vehicles[1]
        flight = Flight(core, BehaviorEngine(core, tasks.safety))
        flight.fence_of = tasks.fence_of
        L = tasks.plan(**req([1]))
        assert (await tasks.upload(L.id)) == {1: "ok"} and c.params["FENCE_ENABLE"] == 1
        await tasks.launch(L.id)                         # the real flow: launch, pause, drag
        assert await wait_for(lambda: v.flight_state == "Flying" and v.alt > 8, 40), (v.flight_state, v.alt)
        await tasks.safety.pause({"type": "drones", "ids": [1]})
        assert await wait_for(lambda: v.paused, 5)
        home = v.home
        out = offset_ll(*home, -80, 0)                   # well outside the plan area (it lies to the north)
        assert _outside_fence(L.fences[1], *out)
        with pytest.raises(ValueError, match="outside this drone's fence"):
            await flight.relocate(1, *out, 10)

        # switch off: the drone's own fence goes off too, and the drag is allowed
        res = await tasks.set_fences(False)
        assert res["result"] == {1: "off"} and c.params["FENCE_ENABLE"] == 0
        await flight.relocate(1, *out, 10)
        assert await wait_for(lambda: distance_m(v.lat, v.lon, *out) < 2, 60), distance_m(v.lat, v.lon, *out)
        assert v.mode_name != "RTL" and not c.fence_was_breached

        # switch on while outside: left off (enabling it would trigger RTL at once)
        res = await tasks.set_fences(True)
        assert "outside" in res["result"][1] and c.params["FENCE_ENABLE"] == 0
    finally:
        sim.cancel()
        await core.stop()


@pytest.mark.asyncio
async def test_write_with_geofences_off_sends_no_fence():
    core, tasks, copters, sim = await setup(1)
    try:
        c = copters[0]
        c.params["FENCE_ENABLE"] = 1                     # an older fence left on the drone
        await tasks.set_fences(False)
        assert c.params["FENCE_ENABLE"] == 0
        assert tasks.fence_of(1) is None
        c.params["FENCE_ENABLE"] = 1
        L = tasks.plan(**req([1]))
        assert (await tasks.upload(L.id)) == {1: "ok"}, tasks.upload_status(L.id)
        assert c.params["FENCE_ENABLE"] == 0 and not c.mission.get(1)
        assert 1 not in tasks.uploaded_fences
    finally:
        sim.cancel()
        await core.stop()
