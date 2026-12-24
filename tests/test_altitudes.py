import pytest
from tests.test_behaviors import setup, teardown, fly_up, FORMATION
from tests.test_e2e import wait_for


@pytest.mark.asyncio
async def test_live_altitudes():
    core, safety, engine, flight, copters, task = await setup(3)
    try:
        with pytest.raises(ValueError):
            flight.set_altitudes({1: 15})
        await fly_up(core, flight)
        assert await wait_for(lambda: all(abs(v.vz) < .1 for v in core.vehicles.values()), 5)
        with pytest.raises(ValueError):
            flight.set_altitudes({1: 13, 2: 125})
        assert copters[0].target[2] == 10
        flight.set_altitudes({2: 13})
        assert await wait_for(lambda: abs(core.vehicles[2].alt-13) < .2, 8)
        result = await engine.start(FORMATION, {}, 1, [2, 3], {2: (8, -8, 3), 3: (-8, -8, 0)})
        run = engine.runs[result["id"]]
        with pytest.raises(ValueError):     # not while they are flying to their places
            flight.set_altitudes({2: 4, 3: 7}, run.id, 0)
        assert await wait_for(lambda: not run.behavior.forming, 40)
        assert await wait_for(lambda: all(f["error_m"] is not None and f["error_m"] < 1 for f in run.status()["followers"]), 12)
        with pytest.raises(ValueError):
            flight.set_altitudes({2: 5})
        with pytest.raises(ValueError):
            flight.set_altitudes({2: -9, 3: 4}, run.id, 0)
        flight.set_altitudes({2: 4, 3: 7}, run.id, 0)
        assert run.offsets == {2: (8, -8, 4), 3: (-8, -8, 7)}
        with pytest.raises(ValueError):
            flight.set_altitudes({2: 1, 3: 5}, run.id, 0)
        assert await wait_for(lambda: abs(core.vehicles[3].alt-17) < .4 and abs(core.vehicles[2].alt-14) < .4, 12)
        flight.set_altitudes({2: 5}, run.id, 1)
        assert run.offsets[2][2] == 5 and run.offsets[3][2] == 7
        await engine.stop(run.id)
    finally:
        await teardown(core, task)
