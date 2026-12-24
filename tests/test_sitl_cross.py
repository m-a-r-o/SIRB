"""Timed cross grids flown by real ArduCopter firmware (SITL), judged by the positions and photos it reports.

    ARDUPILOT_DIR=~/ardupilot pytest tests/test_sitl_cross.py -s
"""
import asyncio
import json
import math
import os
import statistics

import pytest

from swarmctl import timing
from swarmctl.vehicle import AUTO, LOITER

from .flying import F, SITL, Rig, report, wait_for
from .test_photo_flights import AREA

pytestmark = pytest.mark.skipif(not SITL, reason="set ARDUPILOT_DIR to run SITL tests")
RESULTS = os.environ.get("PHOTO_RESULTS")


class Watch:
    """The closest two drones come over the field while both are in the air, and how far each is off its timetable."""

    def __init__(self, rig, L):
        self.closest, self.pair = math.inf, None
        self.task = asyncio.create_task(self.run(rig, L))

    async def run(self, rig, L):
        while True:
            await asyncio.sleep(0.05)
            r = rig.tasks.cross.runs.get(L.id)
            if not r or not r.started:
                continue
            p = [(s, *F.to_xy(rig.v(s).lat, rig.v(s).lon), rig.v(s).alt) for s in L.drones if rig.v(s).airborne]
            p = [q for q in p if q[2] > 25]
            for i, a in enumerate(p):
                for b in p[i + 1:]:
                    d = math.dist(a[1:3], b[1:3])
                    if abs(a[3] - b[3]) < timing.LEVEL_GAP and d < self.closest:
                        self.closest, self.pair = d, (a, b)


async def begin(rig, L):
    await rig.write(L)
    assert await rig.tasks.camera_check(L.id) == {}
    await rig.tasks.launch(L.id)
    w = Watch(rig, L)
    assert await wait_for(lambda: L.id in rig.tasks.cross.runs and rig.tasks.cross.runs[L.id].started, 90), rig.tasks.cross.status()
    run = rig.tasks.cross.runs[L.id]
    assert await wait_for(lambda: all(f.phase == "flying" for f in run.flyers.values()), 30)
    return w, run


def record(name, L, rig, w, run):
    r = report(L, rig)
    row = {"flight": name, "drones": len(L.drones), "planned_closest_m": L.info["timing"]["gap_m"], "closest_m": round(w.closest, 1),
           "gave_way": run.gave_way, "photos_planned": L.info["photos"], "photos": r["photos"], "lines": r["lines"],
           "expected_m": round(L.info["photo_step"], 2), "mean_m": round(statistics.mean(r["spacing"]), 2),
           "min_m": round(min(r["spacing"]), 2), "max_m": round(max(r["spacing"]), 2),
           "stray": len(r["stray"]), "short_lines": len(r["short"])}
    print(row)
    if RESULTS:
        with open(RESULTS, "a") as f:
            f.write(json.dumps(row) + "\n")
    return r


@pytest.mark.asyncio
@pytest.mark.parametrize("n,speed,wind,base", [(2, 5, 0, 0), (3, 5, 0, 6), (5, 5, 0, 12), (2, 8, 8, 20)])
async def test_timed_cross_grid(n, speed, wind, base):
    async with Rig("sitl", n, speedup=6, base=base) as rig:
        if wind:
            for s in rig.ids:
                assert await rig.core.param_set(s, "SIM_WIND_SPD", wind) and await rig.core.param_set(s, "SIM_WIND_DIR", 60)
        L = rig.plan(AREA, altitude=50, speed=speed, side_overlap=60, cross=True, heading=0)
        w, run = await begin(rig, L)
        await rig.finish(L, 200)
        r = record(f"{speed} m/s" + (f", {wind} m/s wind" if wind else ""), L, rig, w, run)
        assert w.closest >= timing.LIVE_GAP, w.pair
        assert not r["stray"] and not r["short"], (r["stray"][:4], r["short"][:3])
        assert max(r["spacing"]) <= L.info["photo_step"] * 1.1


@pytest.mark.asyncio
async def test_paused_in_a_crossing_then_a_lost_link():
    async with Rig("sitl", 2, speedup=4, base=30) as rig:
        rig.sticks_centred()
        L = rig.plan(AREA, altitude=50, speed=5, side_overlap=60, cross=True, heading=0)
        w, run = await begin(rig, L)
        region = next(r for r in run.regions if r.s0 > 60)
        first, second = run.flyers[region.first], run.flyers[region.second]
        assert await wait_for(lambda: first.s > region.s0 - 8, 60)
        await rig.safety.pause({"type": "drones", "ids": [first.sysid]})
        assert await wait_for(lambda: rig.v(first.sysid).mode == LOITER, 5)
        assert await wait_for(lambda: second.held and rig.v(second.sysid).groundspeed < 0.3, 90), second
        assert rig.v(second.sysid).mode == AUTO and second.s < region.u0
        await asyncio.sleep(3)
        await rig.safety.resume({"type": "fleet"})
        assert await wait_for(lambda: not second.held and rig.v(second.sysid).groundspeed > 3, 60)
        back = rig.cut_link(first.sysid)
        await asyncio.sleep(8)
        assert not rig.v(first.sysid).connected and first.phase == "flying"
        back()
        await rig.finish(L, 250)
        r = record("One paused at a crossing, then its link lost", L, rig, w, run)
        assert w.closest >= timing.LIVE_GAP - 1, w.pair
        assert not r["stray"]
