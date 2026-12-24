"""The same surveys flown by real ArduCopter firmware (SITL), judged by where ArduPilot says each photo fired.

    ARDUPILOT_DIR=~/ardupilot pytest tests/test_sitl_photos.py -s
"""
import asyncio
import json
import math
import os
import statistics

import pytest

from swarmctl import commands as C
from swarmctl.camera import overlap
from swarmctl.vehicle import AUTO, LOITER

from .flying import F, SITL, Rig, assign, report, wait_for
from .test_commands import sample
from .test_photo_flights import AREA, SMALL
from .test_route import ROUTE, Watch, at_home, reach

pytestmark = pytest.mark.skipif(not SITL, reason="set ARDUPILOT_DIR to run SITL tests")
RESULTS = os.environ.get("PHOTO_RESULTS")          # a file that gets one line of measurements per flight


def record(name, L, r):
    step, n = L.info["photo_step"], L.info
    row = {"flight": name, "drones": len(L.drones), "lines": r["lines"], "photos_planned": n["photos"], "photos": r["photos"],
           "expected_m": round(step, 2), "mean_m": round(statistics.mean(r["spacing"]), 2),
           "min_m": round(min(r["spacing"]), 2), "max_m": round(max(r["spacing"]), 2),
           "front_overlap": round(overlap(n["length_m"], statistics.mean(r["spacing"])), 1),
           "worst_overlap": round(overlap(n["length_m"], max(r["spacing"])), 1),
           "off_line_m": round(r["off_line"], 2), "stray": len(r["stray"]), "short_lines": len(r["short"])}
    print(row)
    if RESULTS:
        with open(RESULTS, "a") as f:
            f.write(json.dumps(row) + "\n")


FLIGHTS = [(1, False, "distance", 5), (3, False, "distance", 5), (5, False, "distance", 8), (3, False, "time", 5),
           (1, True, "distance", 5), (3, True, "distance", 5), (5, True, "time", 5)]


@pytest.mark.asyncio
@pytest.mark.parametrize("n,cross,trigger,speed", FLIGHTS)
async def test_grids(n, cross, trigger, speed):
    k = FLIGHTS.index((n, cross, trigger, speed))
    async with Rig("sitl", n, speedup=8, base=10 + 6 * k) as rig:
        L = rig.plan(AREA, altitude=50, speed=speed, side_overlap=60 if n < 5 else 75, cross=cross, trigger=trigger, heading=0)
        assert await rig.tasks.camera_check(L.id) == {}
        await rig.fly(L, 200)
        r = report(L, rig)
        record(f"{'Cross grid' if cross else 'Divided grid' if n > 1 else 'Single drone'}, by {trigger}, {speed} m/s", L, r)
        assert not r["stray"], r["stray"][:5]
        assert not r["short"], r["short"][:3]
        assert max(r["spacing"]) <= L.info["photo_step"] * 1.1


@pytest.mark.asyncio
@pytest.mark.parametrize("n,by", [(1, "leader"), (3, "swarm"), (5, "swarm")])
async def test_waypoints(n, by):
    async with Rig("sitl", n, speedup=4, base=60 + n * 6) as rig:
        L = rig.route(ROUTE, photos_by=by)
        assert await rig.tasks.camera_check(L.id) == {}
        w = Watch(rig)
        await rig.write(L)
        await rig.tasks.launch(L.id)
        await reach(rig, L, "flying the route", 200)
        lead = rig.v(rig.ids[0])
        assert lead.mode == AUTO
        await rig.finish(L, 300)
        w.task.cancel()
        assert w.landing == 1 and w.order[-1] == lead.sysid and max(at_home(rig)) < 2, (w.order, at_home(rig))
        assert n == 1 or w.closest >= 3, w.closest
        for s in rig.ids:
            pts = [F.to_xy(p[1], p[2]) for p in rig.v(s).photos]
            gaps = [math.dist(a, b) for a, b in zip(pts, pts[1:])]
            row = {"flight": "Waypoints, " + ("leader" if s == rig.ids[0] else "follower"), "drones": n, "lines": 1, "photos_planned": 11,
                   "photos": len(pts), "expected_m": 10.0, "mean_m": round(statistics.mean(gaps), 2), "min_m": round(min(gaps), 2),
                   "max_m": round(max(gaps), 2), "closest_m": round(w.closest, 1) if n > 1 else None}
            print(row)
            if RESULTS:
                with open(RESULTS, "a") as f:
                    f.write(json.dumps(row) + "\n")
            assert 9 <= len(pts) <= 13 and max(gaps) < 11.5


@pytest.mark.asyncio
async def test_every_command_is_accepted_and_read_back_right():
    """Each command in the catalogue, with a value in every field: write it, let ArduPilot accept it, read it
    back and compare every value and the frame. Then the buttons as they are added."""
    async with Rig("sitl", 1, speedup=1, base=100) as rig:
        s = rig.ids[0]
        home = (0, 16, 0, 0, 0, 0, round(rig.v(s).home[0] * 1e7), round(rig.v(s).home[1] * 1e7), 0.0)
        wrong, frames = {}, 0
        buttons = [((3 if C.located(a["command"]) else 2), a["command"], *(a.get(k, 0) for k in C.FIELDS)) for q in C.QUICK for a in q["add"]]
        buttons = [(f, c, *v[:4], -353632001, 1491652003, 20.0) if C.located(c) else (f, c, *v) for f, c, *v in buttons]
        real = lambda t: (*t[:2], 1.0, *t[3:]) if t[1] == 177 else t          # ArduPilot refuses a jump to an item that isn't there
        for t in [real(sample(c)) for c in C.CATALOGUE.values()] + [sample(C.CATALOGUE[16], fr) for fr in (0, 3, 10)] + buttons:
            try:
                await rig.core.upload_mission(s, [home, t], 0)
                back = await rig.core.download_mission(s, 0)
                if len(back) != 2 or (why := C.difference(t, back[1])):
                    wrong[t[1]] = why if len(back) == 2 else len(back)
            except Exception as e:
                wrong[t[1]] = str(e)
        assert not wrong, wrong


@pytest.mark.asyncio
async def test_common_commands_fly():
    """Every simple button on one flight: ArduPilot runs them and the drone does what they say."""
    async with Rig("sitl", 1, speedup=4, base=106) as rig:
        s, v = rig.ids[0], None
        look = F.to_ll(100, 120)
        acts = lambda *a: {"actions": list(a)}
        L = rig.route([
            (0, 40, acts({"command": 203, "x": 1}, {"command": 1000, "p1": -60})),
            (0, 80, acts({"command": 206, "p1": 5, "p3": 1})),
            (0, 110, acts({"command": 206, "p1": 0}, {"command": 2000, "p2": 1})),
            (0, 140, acts({"command": 2001}, {"command": 183, "p1": 11, "p2": 1750}, {"command": 181, "p1": 0, "p2": 1}, {"command": 93, "p1": 4})),
            (30, 140, acts({"command": 195, "x": look[0], "y": look[1]}, {"command": 2500})),
            (60, 140, acts({"command": 197}, {"command": 2501}, {"command": 115, "p1": 45}, {"command": 93, "p1": 6}, {"command": 178, "p1": 1, "p2": 8})),
            (60, 40, {"speed": 8}),
        ], speed=4)
        missing = await rig.tasks.camera_check(L.id)
        assert list(missing) == [s] and all("video" in m for m in missing[s])          # SITL's servo camera has no video
        await rig.write(L)
        heard, seen = [], {"servo": set(), "yaw": [], "fast": 0.0, "mount": set()}

        def on(v, m):
            if m.get_type() == "SERVO_OUTPUT_RAW":
                seen["servo"].add(m.servo11_raw)
            elif m.get_type() == "GIMBAL_DEVICE_ATTITUDE_STATUS":
                w, x, y, z = m.q
                seen["mount"].add(round(math.degrees(math.asin(max(-1, min(1, 2 * (w * y - z * x)))))))
        rig.core.listeners.append(on)
        await rig.core.set_rate(s, 36, 10)
        await rig.core.set_rate(s, 285, 5)
        await rig.tasks.launch(L.id, skip_camera=True)
        v = rig.v(s)
        await reach(rig, L, "flying the route", 100)
        while L.status == "running" and rig.routes.runs[L.id].phase == "flying the route":
            it = L.missions[s][v.mission_seq - 1]
            heard.append((v.mission_seq, it.command, v.heading, v.groundspeed))
            await asyncio.sleep(0.05)
        await rig.finish(L, 200)
        ys = [F.to_xy(p[1], p[2])[1] for p in v.photos]
        by_dist = [b - a for a, b in zip(ys, ys[1:]) if 80 <= a and b <= 110]
        assert 38 <= ys[0] <= 44 and abs(statistics.mean(by_dist) - 5) < 0.4, ys       # one photo, then every 5 m
        timed = [y for y in ys if 111 < y < 142]
        assert 5 <= len(timed) <= 10, ys                                                 # every second at 4 m/s
        assert not [y for y in ys if y > 143] and len([1 for p in v.photos if F.to_xy(p[1], p[2])[0] > 5]) == 0
        assert 1750 in seen["servo"], seen["servo"]
        assert any(-63 <= m <= -57 for m in seen["mount"]), seen["mount"]
        turned = [h for q, c, h, g in heard if c == 93 and q > 15]
        assert turned and min(abs((h - 45 + 180) % 360 - 180) for h in turned) < 6, turned[-5:]
        assert max(g for *_, g in heard) > 7


@pytest.mark.asyncio
async def test_pause_mid_line_and_a_lost_link():
    async with Rig("sitl", 1, speedup=3, base=112) as rig:
        rig.sticks_centred()
        s = rig.ids[0]
        L = rig.plan(SMALL, altitude=50, speed=8, heading=0)
        await rig.write(L)
        await rig.tasks.launch(L.id)
        v, items = rig.v(s), L.missions[s]
        assert await wait_for(lambda: v.mode == AUTO and items[v.mission_seq - 1].lane == 0 and len(v.photos) > 5, 100)
        await rig.safety.pause({"type": "fleet"})
        assert await wait_for(lambda: v.mode == LOITER and v.groundspeed < 0.3, 20)
        await asyncio.sleep(1.5)
        n = len(v.photos)
        await asyncio.sleep(3)
        assert len(v.photos) == n, "photos went on while paused"
        await rig.safety.resume({"type": "fleet"})
        assert await wait_for(lambda: len(v.photos) > n + 3, 20)
        # the link drops on the second line: the drone carries on by itself, taking photos
        assert await wait_for(lambda: items[v.mission_seq - 1].lane == 1 and v.groundspeed > 5, 60)
        back = rig.cut_link(s)
        n = len(v.photos)
        await asyncio.sleep(5)
        assert not v.connected and len(v.photos) == n
        back()
        assert await wait_for(lambda: v.connected and v.mode == AUTO, 10)
        await rig.finish(L, 200)
        by, stray = assign(L, v)
        assert not stray
        spacing = [math.dist(a, b) for lane in (0, 2) for a, b in zip(by[lane], by[lane][1:])]
        record("Paused mid-line, 8 m/s", L, {**report(L, rig), "spacing": spacing})
        assert max(spacing) < 11.5, spacing


@pytest.mark.asyncio
async def test_a_failed_write_and_a_retry():
    async with Rig("sitl", 2, speedup=1, base=118) as rig:
        a, b = rig.ids
        L = rig.plan(AREA, altitude=50)
        up = rig.core.upload_mission
        calls = []

        async def cut_half_way(s, items, *r, **k):
            if s != b or calls:
                return await up(s, items, *r, **k)
            calls.append(s)
            back = rig.cut_link(s)
            try:
                await up(s, items, *r, **k)
            finally:
                back()
        rig.core.upload_mission = cut_half_way
        res = await rig.tasks.upload(L.id)
        assert res[a] == "ok" and res[b] != "ok" and L.status == "saved", res
        with pytest.raises(ValueError):
            await rig.tasks.launch(L.id)
        assert await wait_for(lambda: not rig.v(b).launch_problem(), 20)
        assert (await rig.tasks.upload(L.id, [b]))[b] == "ok" and L.status == "uploaded"


@pytest.mark.asyncio
async def test_waypoints_pause_then_lose_the_leader():
    async with Rig("sitl", 3, speedup=3, base=124) as rig:
        rig.sticks_centred()
        a, b, c = rig.ids
        L = rig.route([(0, 40, {"actions": [{"command": 206, "p1": 10, "p3": 1}]}), (0, 420)], photos_by="swarm")
        w = Watch(rig)
        await rig.write(L)
        await rig.tasks.launch(L.id)
        await reach(rig, L, "flying the route", 200)
        assert await wait_for(lambda: all(len(rig.v(s).photos) >= 3 for s in rig.ids), 40)
        await rig.safety.pause({"type": "fleet"})
        assert await wait_for(lambda: all(rig.v(s).groundspeed < 0.3 for s in rig.ids), 20)
        await asyncio.sleep(2)
        n = [len(rig.v(s).photos) for s in rig.ids]
        await asyncio.sleep(3)
        assert [len(rig.v(s).photos) for s in rig.ids] == n
        await rig.safety.resume({"type": "fleet"})
        assert await wait_for(lambda: all(len(rig.v(s).photos) > k + 2 for s, k in zip(rig.ids, n)), 40)
        back = rig.cut_link(a)
        await reach(rig, L, "waiting for you", 30)
        assert all(rig.v(s).mode_name == "GUIDED" and rig.v(s).airborne for s in (b, c))
        back()
        assert await wait_for(lambda: rig.v(a).connected and rig.v(a).home is not None, 20)
        rig.routes.land(L.id)
        assert await wait_for(lambda: L.status == "done", 250), rig.routes.status()
        w.task.cancel()
        assert max(at_home(rig)) < 2 and w.closest >= 3, (at_home(rig), w.closest)
