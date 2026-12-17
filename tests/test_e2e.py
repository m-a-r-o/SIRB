"""End-to-end: fake drones on two links each, the real core, safety and task
engine. Covers discovery, planning, upload + read-back, launch, Pause/Resume,
a pilot override during a pause, and the mission finishing."""
import asyncio
import math
import socket
import tempfile

import pytest

from swarmctl.core import Core
from swarmctl.geo import nearest_on_path, offset_ll
from swarmctl import planner as P
from swarmctl.missions import load_plugins
from swarmctl.safety import Safety
from swarmctl.simulator import FakeCopter
from swarmctl.tasks import TaskEngine
from swarmctl.vehicle import AUTO, LOITER

HOME = (-35.3632, 149.1652)


def free_port():
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.bind(("127.0.0.1", 0))
    p = s.getsockname()[1]
    s.close()
    return p


async def wait_for(cond, timeout, step=0.1):
    loop = asyncio.get_running_loop()
    end = loop.time() + timeout
    while loop.time() < end:
        if cond():
            return True
        await asyncio.sleep(step)
    return cond()


async def start_fleet(n, ports, speedup):
    copters = []
    for i in range(n):
        home = offset_ll(*HOME, -230, -40 + i * 6)
        c = FakeCopter(i + 1, home, [("127.0.0.1", p) for p in ports], speedup)
        for l in c.links:
            await l.open()
        copters.append(c)

    async def loop():
        import time
        last = time.monotonic()
        while True:
            await asyncio.sleep(0.05)
            now = time.monotonic()
            dt = (now - last) * speedup
            last = now
            for c in copters:
                c.step(dt)
                c.stream(now)
    task = asyncio.create_task(loop())
    return copters, task


@pytest.mark.asyncio
async def test_full_mission_with_pause_resume_and_override():
    load_plugins()
    p1, p2 = free_port(), free_port()
    core = Core(tempfile.mkdtemp())
    core.add_udp(p1, "127.0.0.1", name="WiFi")
    core.add_udp(p2, "127.0.0.1", name="SiK")
    safety = Safety(core)
    tasks = TaskEngine(core, safety)
    await core.start()
    await tasks.start()
    copters, sim_task = await start_fleet(5, [p1, p2], speedup=15)
    try:
        assert await wait_for(lambda: len(core.vehicles) == 5 and all(v.home for v in core.vehicles.values()), 10)
        # both links seen for every drone
        assert all(len(v.links) == 2 for v in core.vehicles.values())

        area = [offset_ll(*HOME, n, e) for n, e in [(20, -150), (60, 150), (-180, 200), (-200, -170)]]
        nofly = [[offset_ll(*HOME, n, e) for n, e in [(-40, 0), (-40, 40), (-80, 40), (-80, 0)]]]
        L = tasks.plan(kind="split", mission_type="Grid survey",
                       params={"altitude": 30, "speed": 10, "lane_spacing": 30}, area=area, nofly=nofly,
                       drones=[1, 2, 3, 4, 5])
        assert len(L.missions) == 5
        assert not [w for w in L.warnings if "come within" in w], L.warnings

        res = await tasks.upload(L.id)
        assert all(r == "ok" for r in res.values()), res
        assert L.status == "uploaded"
        # no geofence is written and the drones' own fence settings are left alone
        assert all(c.params["FENCE_ENABLE"] == 0 and not c.mission.get(1) for c in copters)
        assert len({c.params["RTL_ALT"] for c in copters}) == 5     # separate RTL altitudes

        await tasks.launch(L.id, stagger_s=0.5)
        assert await wait_for(lambda: all(core.vehicles[s].task_state == "executing" for s in L.drones), 30), \
            {s: core.vehicles[s].task_state for s in L.drones}

        # --- fleet pause: everyone LOITERs and holds position
        r = await safety.pause({"type": "fleet"})
        assert all(r["holding"].values())
        assert all(c.mode == LOITER for c in copters)
        pos = [(c.x, c.y) for c in copters]
        await asyncio.sleep(1.0)
        assert all(abs(c.x - p[0]) < 0.1 and abs(c.y - p[1]) < 0.1 for c, p in zip(copters, pos))

        # --- pilot flips drone 3's RC switch while paused: it must be excluded, never overridden
        copters[2].set_mode(0)   # STABILIZE, not commanded by swarmctl
        assert await wait_for(lambda: core.vehicles[3].excluded != "", 3)
        report = safety.resume_report({"type": "fleet"})
        assert [x["sysid"] for x in report if not x["ready"]] == [3]

        r = await safety.resume({"type": "fleet"}, only_ready=True)
        assert sorted(r["resumed"]) == [1, 2, 4, 5]
        assert all(copters[i].mode == AUTO for i in (0, 1, 3, 4))
        assert copters[2].mode == 0

        # give drone 3 back to the pilot: land it by hand
        copters[2].set_mode(9)

        # --- everything finishes
        assert await wait_for(lambda: L.status == "done", 90), {s: core.vehicles[s].task_state for s in L.drones}
        assert all(not c.armed for c in copters)
        for s in (1, 2, 4, 5):
            p = tasks.progress(L, s)
            assert p["lanes_done"] == p["lanes"]
    finally:
        sim_task.cancel()
        await core.stop()


def lane_segments(L, sysid, home):
    """Planned path for one drone, plus which of its segments are survey lanes."""
    items = L.missions[sysid]
    path = P.path_of(items, home)
    lanes, k = set(), 0
    for it in items:                       # path_of adds one point per takeoff/waypoint, two per land/rtl
        if it.command in (P.NAV_TAKEOFF, P.NAV_WAYPOINT):
            k += 1
            if it.kind == "lane" and k >= 1:
                prev = [i for i in items[:items.index(it)] if i.command == P.NAV_WAYPOINT]
                if prev and prev[-1].kind == "lane" and prev[-1].lane == it.lane:
                    lanes.add(k - 1)       # segment k-1 -> k is this lane
        elif it.command in (P.NAV_LAND, P.NAV_RTL):
            k += 2
    return path, lanes


@pytest.mark.asyncio
async def test_drones_fly_the_planned_lanes():
    """Every drone follows its planned path: on the lanes, and to and from the area."""
    load_plugins()
    p1 = free_port()
    core = Core(tempfile.mkdtemp())
    core.add_udp(p1, "127.0.0.1", name="WiFi")
    safety = Safety(core)
    tasks = TaskEngine(core, safety)
    await core.start()
    await tasks.start()
    copters, sim_task = await start_fleet(4, [p1], speedup=10)
    try:
        assert await wait_for(lambda: len(core.vehicles) == 4 and all(v.home for v in core.vehicles.values()), 10)
        area = [offset_ll(*HOME, n, e) for n, e in [(30, -100), (40, 120), (-150, 140), (-160, -110)]]
        nofly = [[offset_ll(*HOME, n, e) for n, e in [(-40, 0), (-40, 40), (-80, 40), (-80, 0)]]]
        L = tasks.plan(kind="split", mission_type="Grid survey", params={"altitude": 25, "speed": 5, "lane_spacing": 20},
                       area=area, nofly=nofly, drones=[1, 2, 3, 4])
        assert (await tasks.upload(L.id)) == {s: "ok" for s in L.drones}
        paths = {c.sysid: lane_segments(L, c.sysid, core.vehicles[c.sysid].home) for c in copters}
        await tasks.launch(L.id, stagger_s=0.3)
        worst = {c.sysid: 0.0 for c in copters}
        on_lane = {c.sysid: 0 for c in copters}
        nf = __import__("shapely.geometry", fromlist=["Polygon"]).Polygon([(p[1], p[0]) for p in nofly[0]])
        Point = __import__("shapely.geometry", fromlist=["Point"]).Point
        loop = asyncio.get_running_loop()
        end = loop.time() + 120
        while L.status != "done" and loop.time() < end:
            for c in copters:
                if not c.armed or c.z < 1:
                    continue
                lat, lon = c.ll()
                assert not nf.contains(Point(lon, lat)), f"drone {c.sysid} flew into the no-fly zone"
                path, lanes = paths[c.sysid]
                d, seg, _ = nearest_on_path(path, lat, lon)
                worst[c.sysid] = max(worst[c.sysid], d)
                on_lane[c.sysid] += seg in lanes
            await asyncio.sleep(0.02)
        assert L.status == "done"
        assert all(w < 2.0 for w in worst.values()), worst          # fake sim turns within 1.5 m of a waypoint
        assert all(n > 10 for n in on_lane.values()), on_lane        # every drone spent time on its lanes
        for c in copters:                                            # and landed back at home
            assert not c.armed and math.hypot(c.x, c.y) < 2
        for s in L.drones:
            p = tasks.progress(L, s)
            assert p["lanes_done"] == p["lanes"] > 0
    finally:
        sim_task.cancel()
        await core.stop()
