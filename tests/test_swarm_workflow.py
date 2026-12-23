"""The reviewed members and the destination recipient must agree with the run."""
import json
from types import SimpleNamespace
from unittest.mock import AsyncMock, Mock

import pytest

from swarmctl.behaviors import BehaviorEngine
from swarmctl.behaviors.formation import Formation
from swarmctl.server import Server


def station():
    core = SimpleNamespace(vehicles={
        i: SimpleNamespace(connected=True, name=f"Drone {i}", lat=1, gps_fix=3,
                           paused=False, mode=0, airborne=True, flight_state="Flying", task=None, alt=10, position_problem=lambda: "")
        for i in [4, 5, 6]
    })
    safety = SimpleNamespace(hooks_pause=[], hooks_resume=[])
    behaviors = BehaviorEngine(core, safety)
    behaviors.preview = lambda *a: {"problems": [], "paths": []}
    behaviors.start = AsyncMock(return_value={"started": True, "id": "b1"})
    return SimpleNamespace(core=core, safety=safety, tasks=None, flight=AsyncMock(),
                           sim=SimpleNamespace(sysids=[4, 5, 6]), behaviors=behaviors)


def request(**changes):
    return dict({"op": "beh_check", "kind": "Formation (ground-driven)", "leader": 5,
                 "followers": [4, 6], "members": [4, 5, 6], "simulated": [4, 5, 6],
                 "offsets": {"4": [8, -8, 0], "6": [-8, -8, 0]}}, **changes)


@pytest.mark.asyncio
async def test_review_does_not_start_and_start_rechecks():
    s = station()
    assert not (await Server.dispatch(s, request()))["problems"]
    s.behaviors.start.assert_not_awaited()
    s.core.vehicles[4].airborne = False
    s.core.vehicles[4].flight_state = "Grounded"
    result = await Server.dispatch(s, request(op="beh_start"))
    assert not result["started"] and "Drone 4" in result["problems"][0]
    s.behaviors.start.assert_not_awaited()
    s.core.vehicles[4].airborne = True
    s.core.vehicles[4].flight_state = "Flying"
    assert (await Server.dispatch(s, request(op="beh_start")))["started"]
    assert s.behaviors.start.await_args.args[2:4] == (5, [4, 6])


@pytest.mark.asyncio
@pytest.mark.parametrize("change", [
    {"members": [1, 4, 5, 6]}, {"simulated": []},
    {"followers": [4, 4], "members": [4, 5, 4], "simulated": [4, 5]},
    {"followers": [5, 6], "members": [5, 5, 6], "simulated": [5, 6]},
    {"offsets": {"4": [8, 8, 0]}},
    {"offsets": {"4": [8, 8, 0], "6": [float("nan"), -8, 0]}},
])
async def test_inconsistent_start_is_rejected(change):
    s = station()
    assert (await Server.dispatch(s, request(op="beh_start", **change)))["problems"]
    s.behaviors.start.assert_not_awaited()


@pytest.mark.asyncio
async def test_mixed_formation_is_rejected():
    s = station()
    s.sim.sysids = [4]
    result = await Server.dispatch(s, request(simulated=[4]))
    assert "separate" in result["problems"][0]


@pytest.mark.asyncio
async def test_destination_is_only_for_current_leader():
    s = station()
    run = SimpleNamespace(state="running", leader_id=5)
    s.behaviors.runs["b1"] = run
    msg = {"op": "fly_to", "run": "b1", "lat": 0, "lon": 0,
           "scope": {"type": "drones", "ids": [5]}}
    await Server.dispatch(s, msg)
    s.flight.fly_to.assert_awaited_once_with(msg["scope"], 0, 0, None)
    with pytest.raises(ValueError):
        await Server.dispatch(s, dict(msg, scope={"type": "fleet"}))
    run.leader_id = 6
    with pytest.raises(ValueError):
        await Server.dispatch(s, msg)
    run.leader_id, run.state = 5, "stopped"
    with pytest.raises(ValueError):
        await Server.dispatch(s, msg)
    assert s.flight.fly_to.await_count == 1
    s.behaviors.start.assert_not_awaited()


@pytest.mark.asyncio
async def test_shape_change_names_the_run_apart_from_the_message():
    """The page answers by the message's own "id", so the formation can't be named by that key."""
    s, sent = station(), []
    behavior = Formation()
    behavior.change_shape = Mock(return_value={"started": False, "problems": []})
    s.behaviors.runs["b1"] = SimpleNamespace(state="running", behavior=behavior)
    s.dispatch = lambda r: Server.dispatch(s, r)
    ws = SimpleNamespace(send_str=AsyncMock(side_effect=lambda text: sent.append(json.loads(text))))
    await Server._handle(s, ws, {"id": 7, "op": "beh_shape", "run": "b1", "shape": "diamond", "preview": True})
    assert sent[0]["id"] == 7 and sent[0]["ok"]
    assert behavior.change_shape.call_args.kwargs == {"commit": False}
    await Server._handle(s, ws, {"id": 8, "op": "beh_shape", "run": "b1", "shape": "diamond"})
    assert behavior.change_shape.call_args.kwargs == {"commit": True}
    s.behaviors.runs["b1"].behavior = object()          # any other behavior
    await Server._handle(s, ws, {"id": 9, "op": "beh_shape", "run": "b1", "shape": "diamond"})
    assert not sent[-1]["ok"]


@pytest.mark.asyncio
async def test_no_safe_way_into_position_does_not_start():
    s = station()
    s.behaviors.preview = lambda *a: {"problems": ["No safe path. #4 and #6 would pass 0.3 m apart"], "paths": []}
    r = await Server.dispatch(s, request(op="beh_start"))
    assert not r["started"] and "No safe path" in r["problems"][0]
    s.behaviors.start.assert_not_awaited()
