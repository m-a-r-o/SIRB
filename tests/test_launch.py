"""Read-only preview, survey grid, saving, take-off orders and queued landing (fake fleet)."""
import asyncio
import json
import tempfile

import pytest

from swarmctl import planner as P
from swarmctl.core import Core
from swarmctl.geo import distance_m, offset_ll
from swarmctl.missions import load_plugins
from swarmctl.safety import Safety
from swarmctl.tasks import PlanConflict, TaskEngine
from tests.test_e2e import HOME, free_port, start_fleet, wait_for

AREA = [offset_ll(*HOME, n, e) for n, e in [(30, -60), (30, 60), (150, 60), (150, -60)]]


async def setup(n, speedup=10):
    load_plugins()
    port = free_port()
    core = Core(tempfile.mkdtemp())
    core.add_udp(port, "127.0.0.1", name="WiFi")
    safety = Safety(core)
    tasks = TaskEngine(core, safety)
    await core.start()
    await tasks.start()
    copters, sim = await start_fleet(n, [port], speedup)
    assert await wait_for(lambda: len(core.vehicles) == n and all(v.home for v in core.vehicles.values()), 10)
    return core, tasks, copters, sim


def req(drones, **kw):
    r = dict(kind="split", mission_type="Grid survey", params={"altitude": 20, "speed": 5, "lane_spacing": 20},
             area=AREA, nofly=[], drones=drones, name="North")
    r.update(kw)
    return r


def test_survey_grid_needs_no_drones_and_follows_heading():
    g = P.survey_grid(AREA, [], 20)
    assert g["count"] >= 5 and g["auto_heading"]
    ns = P.survey_grid(AREA, [], 20, 0)          # lanes run north-south
    ew = P.survey_grid(AREA, [], 20, 90)         # lanes run east-west
    (a, b) = ns["lanes"][0]
    assert abs(a[1] - b[1]) < 1e-6 and abs(a[0] - b[0]) > 1e-4
    (a, b) = ew["lanes"][0]
    assert abs(a[0] - b[0]) < 1e-6 and abs(a[1] - b[1]) > 1e-4
    assert P.survey_grid(AREA, [], 10)["count"] > g["count"]
    with pytest.raises(ValueError):
        P.survey_grid(AREA[:2], [], 20)


@pytest.mark.asyncio
async def test_preview_is_read_only_and_save_is_staged():
    core, tasks, copters, sim = await setup(3)
    try:
        plans = core.data_dir / "plans.json"
        before = plans.read_text() if plans.exists() else None
        d = tasks.preview(**req([1, 2]))
        assert d["drones"] and d["missions"] and not tasks.layers
        assert (plans.read_text() if plans.exists() else None) == before
        assert all(core.vehicles[s].task_state in ("", None) for s in (1, 2))
        A = tasks.plan(**req([1, 2]))                      # saved
        assert A.status == "saved" and json.loads(plans.read_text())[0]["name"] == "North"
        # preview showing a clash with A, without changing A
        d = tasks.preview(**req([2, 3], name="South"))
        assert d["clash"][0]["id"] == A.id and d["clash"][0]["drones"] == [2]
        assert A.drones == [1, 2] or sorted(A.drones) == [1, 2]
        with pytest.raises(PlanConflict):
            tasks.plan(**req([2, 3], name="South"))
        # an invalid replacement leaves A untouched
        with pytest.raises(ValueError):
            tasks.plan(replace=True, **req([2, 3], name="South", params={"speed": 0}))
        assert sorted(A.drones) == [1, 2] and len(tasks.layers) == 1
        B = tasks.plan(replace=True, **req([2, 3], name="South"))
        assert A.drones == [1] and sorted(B.drones) == [2, 3]
        with pytest.raises(ValueError):
            P.launch_options({"takeoff": "sideways"})
    finally:
        sim.cancel()
        await core.stop()


@pytest.mark.asyncio
async def test_distance_takeoff_and_queued_landing():
    core, tasks, copters, sim = await setup(3, speedup=8)
    try:
        L = tasks.plan(**req([1, 2, 3], launch={"takeoff": "distance", "clear_m": 15, "landing": "queue"}))
        assert not [w for w in L.warnings if "come within" in w], L.warnings
        assert all(r == "ok" for r in (await tasks.upload(L.id)).values())
        order = list(L.drones)
        homes = {s: core.vehicles[s].home for s in order}
        await tasks.launch(L.id)
        took_off, descending_together, held = {}, 0, set()
        loop = asyncio.get_running_loop()
        end = loop.time() + 150
        prev_alt = {s: 0.0 for s in order}
        while L.status != "done" and loop.time() < end:
            for k, s in enumerate(order):
                c = copters[s - 1]
                if s not in took_off and c.z > 0.5:
                    took_off[s] = True
                    if k:                                     # the previous drone was already clear
                        p = core.vehicles[order[k - 1]]
                        assert distance_m(*homes[s], p.lat, p.lon) >= 13, (s, distance_m(*homes[s], p.lat, p.lon))
                if core.vehicles[s].task_state == "holding to land":
                    held.add(s)
            # at most one drone in its final descent (LAND item, going down) at any time
            down = [s for s in order if copters[s - 1].mode == 3 and copters[s - 1].seq ==
                    next(n for n, it in enumerate(L.missions[s], 1) if it.command == P.NAV_LAND)
                    and copters[s - 1].z < prev_alt[s] - 1e-3 and copters[s - 1].z > 0.2]
            descending_together = max(descending_together, len(down))
            prev_alt = {s: copters[s - 1].z for s in order}
            await asyncio.sleep(0.05)
        assert L.status == "done", {s: core.vehicles[s].task_state for s in order}
        assert len(took_off) == 3
        assert descending_together <= 1
        assert all(not c.armed for c in copters)
    finally:
        sim.cancel()
        await core.stop()


@pytest.mark.asyncio
async def test_upload_status_per_drone_retry_and_leave_out():
    core, tasks, copters, sim = await setup(4)
    try:
        L = tasks.plan(**req([1, 2, 3, 4]))
        for l in copters[2].links:          # drone 3 stops hearing the ground station
            l.up = False
        seen = set()

        async def watch():
            while True:
                for st in tasks.upload_status(L.id).values():
                    seen.add(st["step"])
                await asyncio.sleep(0.02)
        w = asyncio.create_task(watch())
        res = await tasks.upload(L.id)
        w.cancel()
        st = tasks.upload_status(L.id)
        assert res[3] != "ok" and st["3"]["step"] == "failed" and "timed out" in st["3"]["error"], st
        assert all(st[str(s)]["step"] == "verified" for s in (1, 2, 4)), st
        assert "mission" in seen, seen          # read-back is too quick on localhost to catch
        assert L.status == "saved"               # not launchable while one drone failed
        with pytest.raises(ValueError):
            await tasks.launch(L.id)

        # retry just drone 3 once its link is back: the others are not re-sent
        for l in copters[2].links:
            l.up = True
        assert await wait_for(lambda: core.vehicles[3].connected, 10)
        t_before = {s: tasks.uploads[L.id][s]["t"] for s in (1, 2, 4)}
        res = await tasks.upload(L.id, only=[3])
        assert res == {3: "ok"}
        assert all(tasks.uploads[L.id][s]["t"] == t_before[s] for s in (1, 2, 4))
        assert L.status == "uploaded"

        # leave a failed drone out: the rest become launchable
        tasks.delete(L.id)
        L2 = tasks.plan(**req([1, 2], name="South", area=[offset_ll(*HOME, n, e) for n, e in
                                                         [(-150, -60), (-150, 60), (-30, 60), (-30, -60)]]))
        for l in copters[1].links:
            l.up = False
        await tasks.upload(L2.id)
        assert L2.status == "saved"
        out = tasks.drop_failed(L2.id)
        assert out == {"dropped": [2]} and L2.drones == [1] and L2.status == "uploaded"
        assert any("left out" in w for w in L2.warnings)
    finally:
        sim.cancel()
        await core.stop()
