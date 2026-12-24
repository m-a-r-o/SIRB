"""Exercise both types of path with a real Fast fleet and the normal behavior engine."""
import asyncio
from types import SimpleNamespace

import pytest

from swarmctl.behaviors import BehaviorEngine
from swarmctl.core import Core
from swarmctl.flight import Flight
from swarmctl.geo import distance_m, offset_ll
from swarmctl.safety import Safety
from swarmctl.server import Server
from swarmctl.simulator import run
from tests.test_e2e import HOME, free_port, wait_for
from tests.test_swarm_workflow import station, request


@pytest.mark.asyncio
async def test_no_route_outside_fast():
    s = station()
    s.sim.engine = "sitl"
    response = await Server.dispatch(s, request(op="beh_start", route={"points": [], "loop": False}))
    assert "Fast simulator" in response["problems"][0]
    s.behaviors.start.assert_not_awaited()


@pytest.mark.asyncio
@pytest.mark.parametrize("loop", [True, False])
async def test_route(tmp_path, loop):
    port = free_port()
    core = Core(tmp_path)
    core.add_udp(port, "127.0.0.1", name="Test")
    safety = Safety(core)
    engine = BehaviorEngine(core, safety)
    flight = Flight(core, engine)
    sim = SimpleNamespace(engine="fast", ctrl={}, sysids=[1, 2, 3])
    s = SimpleNamespace(core=core, safety=safety, behaviors=engine, tasks=None, sim=sim, flight=flight)
    await core.start()
    task = asyncio.create_task(run(3, [("127.0.0.1", port)], *HOME, 1, ctrl=sim.ctrl))
    try:
        assert await wait_for(lambda: len(core.vehicles)==3 and all(v.lat for v in core.vehicles.values()), 10)
        await asyncio.sleep(1)
        await flight.takeoff({"type":"fleet"}, 10, stagger=.2)
        assert await wait_for(lambda: min(v.alt for v in core.vehicles.values())>9.9, 15)
        corners = [(5, 0), (17, 0), (17, 12), (5, 12)] if loop else [(5, 0), (9, 12), (20, 6)]
        points = [list(offset_ll(*HOME, n, e)) for n,e in corners]
        back = -8 if loop else 0
        q = request(op="beh_start", members=sim.sysids, simulated=sim.sysids, leader=1, followers=[2,3],
                    offsets={2:[8,back,0],3:[-8,back,0]}, route={"points":points,"loop":loop})
        result = await Server.dispatch(s, q)
        assert result["started"], result
        active = engine.runs[result["id"]]
        # drone 3 crosses past the leader to its place first, slowly and at another height
        early = []

        def formed():
            forming = active.behavior.forming
            early.append(forming and active.route["current"] is not None)
            return not forming
        assert await wait_for(formed, 40), active.behavior.live(active)
        assert not any(early)
        for index in list(range(len(points))) + ([0] if loop else []):
            assert await wait_for(lambda: active.route["current"] == index, 15), active.route
        assert await wait_for(lambda: active.route.get("finished"), 15), active.route
        assert "complete" in active.route["state"]
        assert distance_m(*sim.ctrl["copters"][1].ll(), *points[index]) < .3
        assert await wait_for(lambda: all(f["error_m"] < 1 for f in active.status()["followers"]), 6)
        await engine.stop(active.id)
    finally:
        task.cancel()
        await asyncio.gather(task, return_exceptions=True)
        await core.stop()
