"""Integration test against real ArduCopter SITL firmware.

Skipped unless ARDUPILOT_DIR points at an ArduPilot checkout with a SITL build:
    ARDUPILOT_DIR=~/ardupilot pytest tests/test_sitl.py -s
"""
import asyncio
import os
import subprocess
import sys
import tempfile
from pathlib import Path

import pytest

from swarmctl.core import Core
from swarmctl.geo import nearest_on_path, offset_ll
from swarmctl.missions import load_plugins
from swarmctl.planner import FENCE_INCLUSION
from swarmctl.safety import Safety
from swarmctl.sim_manager import SimManager
from swarmctl.tasks import TaskEngine
from swarmctl.vehicle import AUTO, LOITER

AP = os.environ.get("ARDUPILOT_DIR")
pytestmark = pytest.mark.skipif(not AP, reason="set ARDUPILOT_DIR to run SITL tests")
HOME = (-35.3632, 149.1652)
N = 3
PORT = 14560


async def wait_for(cond, timeout, step=0.2):
    loop = asyncio.get_running_loop()
    end = loop.time() + timeout
    while loop.time() < end:
        if cond():
            return True
        await asyncio.sleep(step)
    return cond()


async def settled(core, seconds=20):
    """On the ground in STABILIZE, ArduPilot says it is ready before it has the position estimate GUIDED needs."""
    good = 0
    for _ in range(300):
        good = good + 1 if not any(v.launch_problem() for v in core.vehicles.values()) else 0
        if good > seconds * 5:
            return True
        await asyncio.sleep(0.2)
    return False


@pytest.mark.asyncio
async def test_sitl_mission_pause_resume_rtl():
    load_plugins()
    work = tempfile.mkdtemp()
    sitl = subprocess.Popen([sys.executable, str(Path(__file__).parent.parent / "tools/sitl_fleet.py"),
                             "--ardupilot", AP, "--count", str(N), "--speedup", "2",
                             "--gcs", f"127.0.0.1:{PORT}", "--workdir", work])
    core = Core(tempfile.mkdtemp())
    core.add_udp(PORT, "127.0.0.1", name="WiFi")
    safety = Safety(core)
    tasks = TaskEngine(core, safety)
    await core.start()
    await tasks.start()
    try:
        ids = list(range(1, N + 1))
        assert await wait_for(lambda: len(core.vehicles) == N, 30), "SITL drones did not appear"
        ok = await wait_for(lambda: all(v.home and v.gps_fix >= 3 and v.prearm_ok for v in core.vehicles.values()), 120)
        assert ok, {s: (v.home, v.gps_fix, v.prearm_ok, v.texts[-1:] if v.texts else "") for s, v in core.vehicles.items()}
        assert await settled(core)

        area = [offset_ll(*HOME, n, e) for n, e in [(40, -60), (40, 120), (240, 120), (240, -60)]]
        L = tasks.plan(kind="split", mission_type="Grid survey",
                       params={"altitude": 20, "speed": 8, "lane_spacing": 15}, area=area, nofly=[], drones=ids)
        print("plan stats", L.stats, L.warnings)
        res = await tasks.upload(L.id)
        assert all(r == "ok" for r in res.values()), res

        await tasks.launch(L.id, stagger_s=2)
        assert await wait_for(lambda: all(core.vehicles[s].task_state == "executing" for s in ids), 90), \
            {s: (core.vehicles[s].task_state, core.vehicles[s].excluded, core.vehicles[s].mode_name) for s in ids}

        r = await safety.pause({"type": "fleet"})
        assert all(r["holding"].values()), r
        assert all(core.vehicles[s].mode == LOITER for s in ids)
        seq_before = {s: core.vehicles[s].mission_seq for s in ids}
        await asyncio.sleep(3)
        assert {s: core.vehicles[s].mission_seq for s in ids} == seq_before    # nobody advanced while paused

        r = await safety.resume({"type": "fleet"})
        assert sorted(r["resumed"]) == ids, r
        assert all(core.vehicles[s].mode == AUTO for s in ids)
        # ArduCopter resumes the same mission item after AUTO is re-entered
        assert all(core.vehicles[s].mission_seq >= seq_before[s] for s in ids)

        await asyncio.sleep(3)
        r = await safety.rtl({"type": "fleet"})
        assert all(r["result"].values()), r
        assert await wait_for(lambda: all(not core.vehicles[s].armed for s in ids), 180), \
            {s: (core.vehicles[s].mode_name, core.vehicles[s].alt) for s in ids}
    finally:
        sitl.terminate()
        sitl.wait(10)
        await core.stop()


@pytest.mark.asyncio
@pytest.mark.asyncio
async def test_sitl_survey_follows_planned_path():
    """Real firmware flies the whole survey at 5 m/s: on its lanes, to and from the area, and home."""
    from tests.test_e2e import lane_segments
    load_plugins()
    work = tempfile.mkdtemp()
    sitl = subprocess.Popen([sys.executable, str(Path(__file__).parent.parent / "tools/sitl_fleet.py"),
                             "--ardupilot", AP, "--count", str(N), "--speedup", "2",
                             "--gcs", f"127.0.0.1:{PORT}", "--workdir", work])
    core = Core(tempfile.mkdtemp())
    core.add_udp(PORT, "127.0.0.1", name="WiFi")
    safety = Safety(core)
    tasks = TaskEngine(core, safety)
    await core.start()
    await tasks.start()
    try:
        ids = list(range(1, N + 1))
        assert await wait_for(lambda: len(core.vehicles) == N, 30), "SITL drones did not appear"
        assert await wait_for(lambda: all(v.home and v.gps_fix >= 3 and v.prearm_ok for v in core.vehicles.values()), 120)
        assert await settled(core)
        area = [offset_ll(*HOME, n, e) for n, e in [(30, -50), (30, 90), (110, 90), (110, -50)]]
        L = tasks.plan(kind="split", mission_type="Grid survey",
                       params={"altitude": 15, "speed": 5, "lane_spacing": 15}, area=area, nofly=[], drones=ids)
        res = await tasks.upload(L.id)
        assert all(r == "ok" for r in res.values()), res
        paths = {s: lane_segments(L, s, core.vehicles[s].home) for s in ids}
        for s in ids:                                   # position at 10 Hz for an accurate track
            await core.set_rate(s, 33, 10)
        await tasks.launch(L.id, stagger_s=2)
        worst, lane_worst, lane_n = {s: 0.0 for s in ids}, {s: 0.0 for s in ids}, {s: 0 for s in ids}
        landing_together = 0
        loop = asyncio.get_running_loop()
        end = loop.time() + 400
        while L.status != "done" and loop.time() < end:
            landing_together = max(landing_together, sum(1 for s in ids if core.vehicles[s].armed and
                                                         core.vehicles[s].task_state == "landing"))
            for s in ids:
                v = core.vehicles[s]
                if not v.armed or v.alt < 2 or v.lat is None or v.mode != AUTO:
                    continue
                path, lanes = paths[s]
                d, seg, t = nearest_on_path(path, v.lat, v.lon)
                worst[s] = max(worst[s], d)
                if seg in lanes and 0.1 < t < 0.9:     # the straight part of a lane
                    lane_worst[s] = max(lane_worst[s], d)
                    lane_n[s] += 1
            await asyncio.sleep(0.1)
        print("worst off-path (m)", {s: round(w, 2) for s, w in worst.items()},
              "worst on lanes (m)", {s: round(w, 2) for s, w in lane_worst.items()}, "lane samples", lane_n)
        assert L.status == "done", {s: (core.vehicles[s].task_state, core.vehicles[s].mode_name) for s in ids}
        assert all(n > 20 for n in lane_n.values()), lane_n
        # queued landing (the default): released one at a time by the ground station, not by timeout
        cleared = [e["sysid"] for e in core.events if "Cleared to land" in e["text"]]
        print("landing order", cleared, "most landing at once", landing_together)
        assert sorted(cleared) == ids and landing_together == 1
        assert all(w < 2.0 for w in lane_worst.values()), lane_worst
        assert all(w < 8.0 for w in worst.values()), worst      # ArduCopter rounds corners a little
        for s in ids:
            p = tasks.progress(L, s)
            assert p["lanes_done"] == p["lanes"] > 0, p
            v = core.vehicles[s]
            assert not v.armed and nearest_on_path([v.home, v.home], v.lat, v.lon)[0] < 3
    finally:
        sitl.terminate()
        sitl.wait(10)
        await core.stop()


@pytest.mark.asyncio
@pytest.mark.parametrize("kind", ["Formation (ground-driven)", "Follow (onboard FOLLOW mode)"])
async def test_sitl_leader_follower(kind):
    """Take off with the swarm buttons, fly the leader with Fly here, followers hold their slots."""
    from swarmctl.behaviors import BehaviorEngine
    from swarmctl.flight import Flight
    from swarmctl.geo import distance_m
    from swarmctl.vehicle import FOLLOW, GUIDED

    work = tempfile.mkdtemp()
    port = PORT + 5
    sitl = subprocess.Popen([sys.executable, str(Path(__file__).parent.parent / "tools/sitl_fleet.py"),
                             "--ardupilot", AP, "--count", str(N), "--speedup", "1",
                             "--gcs", f"127.0.0.1:{port}", "--workdir", work])
    core = Core(tempfile.mkdtemp())
    core.add_udp(port, "127.0.0.1", name="WiFi")
    safety = Safety(core)
    beh = BehaviorEngine(core, safety)
    flight = Flight(core, beh)
    await core.start()
    try:
        ids = list(range(1, N + 1))
        assert await wait_for(lambda: len(core.vehicles) == N, 30), "SITL drones did not appear"
        assert await wait_for(lambda: all(v.home and v.gps_fix >= 3 and v.prearm_ok for v in core.vehicles.values()), 120)
        assert await settled(core)
        for _ in range(6):
            r = await flight.takeoff({"type": "drones", "ids": [s for s in ids if not core.vehicles[s].airborne]}, 15)
            if all(core.vehicles[s].airborne for s in ids):
                break
            await asyncio.sleep(5)
        assert await wait_for(lambda: all(core.vehicles[s].alt > 13 and core.vehicles[s].flight_state == "Flying"
                                          for s in ids), 40)

        slots = {2: (-10.0, -8.0, 0.0), 3: (10.0, -8.0, 0.0)}
        r = await beh.start(kind, {}, 1, [2, 3], slots)
        assert r["started"], r
        run = beh.runs[r["id"]]
        want = FOLLOW if "onboard" in kind else GUIDED
        assert all(core.vehicles[s].mode == want for s in (2, 3))

        def errs():
            return {s: round(distance_m(core.vehicles[s].lat, core.vehicles[s].lon, *run.targets[s][:2]), 1)
                    if s in run.targets else 999 for s in (2, 3)}

        # SITL drones start 6 m apart in a row; give them time to reach their slots
        assert await wait_for(lambda: not getattr(run.behavior, "forming", False) and max(errs().values()) < 3, 90), \
            (errs(), run.status())
        dest = offset_ll(*HOME, 120, 80)
        await flight.fly_to({"type": "drones", "ids": [1]}, *dest)
        worst = 0.0
        cruise = []                     # errors once the leader has been at cruise speed for 10 s
        for _ in range(40):
            await asyncio.sleep(1)
            worst = max(worst, *errs().values())
            if _ >= 12 and core.vehicles[1].groundspeed > 4.5:
                cruise.append(max(errs().values()))
            L1 = core.vehicles[1]
            print("t", _, "lead spd", round(L1.groundspeed, 1), "hdg", round(L1.heading), "errs", errs(),
                  "f2 spd", round(core.vehicles[2].groundspeed, 1))
            if distance_m(core.vehicles[1].lat, core.vehicles[1].lon, *dest) < 3:
                break
        print(kind, "worst slot error while moving", worst, "settled", errs())
        assert await wait_for(lambda: max(errs().values()) < 3, 20), errs()
        # steady formation flight: within 2 m of the slot. The start-up peak comes from the leader
        # turning towards its destination, which swings the slots round (Mission Planner does the same)
        assert len(cruise) >= 8 and max(cruise[-8:]) < 2.0, cruise
        assert worst < 15, worst
        # speed parameters are put back when the behavior stops
        await beh.stop(run.id)
        assert not beh._load_saved(), beh._load_saved()

        r = await safety.land({"type": "fleet"})
        assert await wait_for(lambda: all(not core.vehicles[s].armed for s in ids), 90)
    finally:
        sitl.terminate()
        sitl.wait(10)
        await core.stop()


@pytest.mark.asyncio
async def test_sitl_change_shape_in_flight():
    """Every shape in turn on real firmware, the leader flying a square. Reports the smallest distance."""
    import itertools
    import math

    from swarmctl.behaviors import BehaviorEngine
    from swarmctl.behaviors.shapes import SHAPES, slots
    from swarmctl.flight import Flight
    from swarmctl.geo import distance_m

    n = int(os.environ.get("SITL_SHAPE_DRONES", 5))
    port = PORT + 10
    sitl = subprocess.Popen([sys.executable, str(Path(__file__).parent.parent / "tools/sitl_fleet.py"),
                             "--ardupilot", AP, "--count", str(n), "--speedup", "1",
                             "--gcs", f"127.0.0.1:{port}", "--workdir", tempfile.mkdtemp()])
    core = Core(tempfile.mkdtemp())
    core.add_udp(port, "127.0.0.1", name="WiFi")
    safety = Safety(core)
    beh = BehaviorEngine(core, safety)
    flight = Flight(core, beh)
    await core.start()
    try:
        ids = list(range(1, n + 1))
        vs = core.vehicles
        assert await wait_for(lambda: len(vs) == n, 30), "SITL drones did not appear"
        assert await wait_for(lambda: all(v.home and v.gps_fix >= 3 and v.prearm_ok for v in vs.values()), 120)
        for _ in range(6):                  # the position estimate can take a moment longer than the pre-arm flag
            r = await flight.takeoff({"type": "drones", "ids": [s for s in ids if not vs[s].airborne]}, 20)
            if all(v.airborne for v in vs.values()):
                break
            await asyncio.sleep(5)
        assert await wait_for(lambda: all(v.alt > 18 and v.flight_state == "Flying" for v in vs.values()), 60)
        for s in ids:
            await core.set_rate(s, 33, 10)

        shape = os.environ.get("SITL_SHAPE_FROM", "v")
        r = await beh.start("Formation (ground-driven)", {}, 1, ids[1:],
                            {i + 2: (*s, 0.0) for i, s in enumerate(slots(shape, n - 1, 8.0))})
        assert r["started"], r
        run = beh.runs[r["id"]]
        run.layout = {"shape": shape, "spacing": 8.0}
        errors = lambda: [f["error_m"] if f["error_m"] is not None else 99 for f in run.status()["followers"]]
        assert await wait_for(lambda: max(errors()) < 2, 60), errors()

        closest = [math.inf, None]
        results = []

        def look():
            now = asyncio.get_running_loop().time()
            for a, b in itertools.combinations(vs.values(), 2):
                d = math.hypot(distance_m(a.lat, a.lon, b.lat, b.lon), a.alt - b.alt)
                if d < closest[0]:
                    closest[:] = d, (a.sysid, b.sysid, shape, now)

        corners = itertools.cycle([offset_ll(*HOME, *p) for p in [(120, 0), (120, 120), (0, 120), (0, 0)]])
        corner = next(corners)
        await flight.fly_to({"type": "drones", "ids": [1]}, *corner)

        async def fly_until(done, timeout):
            nonlocal corner
            end = asyncio.get_running_loop().time() + timeout
            while not done() and asyncio.get_running_loop().time() < end:
                look()
                if distance_m(vs[1].lat, vs[1].lon, *corner) < 4:
                    corner = next(corners)
                    await flight.fly_to({"type": "drones", "ids": [1]}, *corner)
                await asyncio.sleep(0.05)
            return done()

        await fly_until(lambda: False, 6)
        for shape in [s for s in SHAPES if s != shape] + [shape]:
            closest = [math.inf, None]
            before = len(core.events)
            r = run.behavior.change_shape(run, shape)
            assert r["started"], (shape, r)

            def state():            # a wide group may still be turning after the leader once the shape is reached
                c = run.behavior.change
                return "done" if c is None or c.arrived else c.state
            await fly_until(lambda: state() in ("done", "frozen"), 120)
            frozen = run.behavior.change.reason if state() == "frozen" else ""
            await fly_until(lambda: False, 4)
            for _ in range(3 if frozen else 0):     # pick it again, as the operator would
                assert run.behavior.change_shape(run, shape)["started"]
                await fly_until(lambda: state() in ("done", "frozen"), 120)
                if state() == "done":
                    break
            assert state() == "done", run.status()
            results.append((shape, r["by_height"], r["gap"], round(closest[0], 2), closest[1][:2], frozen))
            print(*results[-1], flush=True)
            assert closest[0] >= 1.0, results
        print("smallest distance", min(x[3] for x in results), "froze", sum(bool(x[5]) for x in results))
        await beh.stop(run.id)
    finally:
        sitl.terminate()
        sitl.wait(10)
        await core.stop()


@pytest.mark.asyncio
async def test_sitl_forming_up_with_everyone_on_the_wrong_side():
    """Five drones take off in a row and all have to swap sides around the leader in the middle."""
    import itertools
    import math

    from swarmctl.behaviors import BehaviorEngine
    from swarmctl.flight import Flight
    from swarmctl.geo import distance_m

    port = PORT + 15
    sitl = subprocess.Popen([sys.executable, str(Path(__file__).parent.parent / "tools/sitl_fleet.py"),
                             "--ardupilot", AP, "--count", "5", "--speedup", "1",
                             "--gcs", f"127.0.0.1:{port}", "--workdir", tempfile.mkdtemp()])
    core = Core(tempfile.mkdtemp())
    core.add_udp(port, "127.0.0.1", name="WiFi")
    beh = BehaviorEngine(core, Safety(core))
    flight = Flight(core, beh)
    await core.start()
    try:
        vs = core.vehicles
        assert await wait_for(lambda: len(vs) == 5, 30), "SITL drones did not appear"
        assert await wait_for(lambda: all(v.home and v.gps_fix >= 3 and v.prearm_ok for v in vs.values()), 120)
        for _ in range(6):
            await flight.takeoff({"type": "drones", "ids": [s for s in vs if not vs[s].airborne]}, 20)
            if all(v.airborne for v in vs.values()):
                break
            await asyncio.sleep(5)
        assert await wait_for(lambda: all(v.alt > 18 and v.flight_state == "Flying" for v in vs.values()), 60)
        for s in vs:
            await core.set_rate(s, 33, 10)
        await asyncio.sleep(3)
        # the row runs west to east in order of id
        row = sorted(vs, key=lambda s: vs[s].lon)
        lead = row[2]
        north = vs[lead].heading > 270 or vs[lead].heading < 90
        far, near, near2, far2 = [s for s in row if s != lead]
        side = 1 if north else -1
        slots = {far: (16 * side, -16, 0), near: (8 * side, -8, 0), near2: (-8 * side, -8, 0), far2: (-16 * side, -16, 0)}
        kind = "Formation (ground-driven)"
        shown = beh.preview(kind, {}, lead, list(slots), slots)
        print("plan", shown["by_height"], shown["gap"], shown["seconds"], shown["problems"])
        assert not shown["problems"] and shown["by_height"]
        r = await beh.start(kind, {}, lead, list(slots), slots)
        assert r["started"], r
        run, closest, freezes = beh.runs[r["id"]], math.inf, []
        end = asyncio.get_running_loop().time() + 200
        while run.behavior.forming and asyncio.get_running_loop().time() < end:
            for a, b in itertools.combinations(vs.values(), 2):
                closest = min(closest, math.hypot(distance_m(a.lat, a.lon, b.lat, b.lon), a.alt - b.alt))
            if run.behavior.change.state == "frozen":
                freezes.append(run.behavior.change.reason)
                await asyncio.sleep(3)
                run.behavior.form_up(run)
            await asyncio.sleep(0.05)
        print("closest", round(closest, 2), "freezes", freezes)
        assert not run.behavior.forming, run.status()
        assert closest >= 1.0
        assert max(f["error_m"] for f in run.status()["followers"]) < 2.5
        await beh.stop(run.id)
    finally:
        sitl.terminate()
        sitl.wait(10)
        await core.stop()


@pytest.mark.asyncio
async def test_sitl_restart_forgets_the_last_simulations_fence(tmp_path):
    """A fence around somewhere else, left by one simulation, must not stop the next one from arming."""
    core = Core(tmp_path)
    core.add_udp(PORT, "127.0.0.1", name="WiFi")
    await core.start()
    sim = SimManager(core)
    sim.set_sitl_path(AP)

    async def ready():
        await sim.start("sitl", 1, speedup=5, lat=HOME[0], lon=HOME[1])
        assert await wait_for(lambda: 1 in core.vehicles, 60), "SITL drone did not appear"
        return await wait_for(lambda: core.vehicles[1].home and core.vehicles[1].prearm_ok, 90)

    try:
        assert await ready()
        box = [offset_ll(*HOME, n, e) for n, e in [(50, 50), (50, 150), (150, 150), (150, 50)]]
        await core.upload_mission(1, [(0, FENCE_INCLUSION, 4, 0, 0, 0, int(a * 1e7), int(b * 1e7), 0.0) for a, b in box], 1)
        assert await core.param_set(1, "FENCE_TYPE", 4) and await core.param_set(1, "FENCE_ENABLE", 1)
        assert await wait_for(lambda: any("breaching" in t[2] for t in core.vehicles[1].texts), 60)
        await sim.stop()

        assert await ready(), core.vehicles[1].texts
        assert await core.param_get(1, "FENCE_ENABLE") == 0
        assert not await core.download_mission(1, 1)
    finally:
        await sim.stop()
        await core.stop()
