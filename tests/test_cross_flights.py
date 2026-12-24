"""Timed cross grids flown end to end in the Fast simulator, judged by where the drones really were."""
import asyncio
import math

import pytest

from swarmctl import timing
from swarmctl.vehicle import AUTO, LOITER

from .flying import F, Rig, report, wait_for

FIELD = [(-30, 60), (90, 60), (90, 180), (-30, 180)]


class Truth:
    """How close the simulated drones really come while they fly the grid, from take-off spots at different heights."""

    def __init__(self, rig, L):
        self.rig, self.L, self.closest = rig, L, math.inf
        self.task = asyncio.create_task(self.watch())

    async def watch(self):
        copters = self.rig.sim.ctrl["copters"]
        while True:
            await asyncio.sleep(0.03)
            run = self.rig.tasks.cross.runs.get(self.L.id)
            if not run or not run.started:
                continue
            p = []
            for s in self.L.drones:
                c, x = copters[s], F.to_xy(*copters[s].ll())
                if c.z > 2 and x[1] > 25:                       # over the field, not at the launch spots 6 m apart
                    p.append((*x, c.z))
            for i, a in enumerate(p):
                for b in p[i + 1:]:
                    if abs(a[2] - b[2]) < timing.LEVEL_GAP:
                        self.closest = min(self.closest, math.dist(a[:2], b[:2]))


def grid(rig, **p):
    return rig.plan(FIELD, altitude=52, speed=5, side_overlap=60, cross=True, heading=0, **p)


async def begin(rig, L):
    await rig.write(L)
    await rig.tasks.launch(L.id)
    truth = Truth(rig, L)
    cross = rig.tasks.cross
    assert await wait_for(lambda: L.id in cross.runs and cross.runs[L.id].started, 60), cross.status()
    run = cross.runs[L.id]
    assert await wait_for(lambda: all(f.phase == "flying" for f in run.flyers.values()), 20)
    return truth, run


def on_lines(L, rig, tolerance=1.0):
    r = report(L, rig)
    assert not r["stray"] and not r["short"], (r["stray"][:4], r["short"][:3])
    assert max(r["spacing"]) <= L.info["photo_step"] + tolerance
    return r


@pytest.mark.asyncio
@pytest.mark.parametrize("n,trigger", [(2, "distance"), (3, "time"), (4, "distance")])
async def test_both_directions_are_flown_at_once_with_every_photo(n, trigger):
    async with Rig("fast", n, speedup=5) as rig:
        L = grid(rig, trigger=trigger)
        assert L.info["timing"]["gap_m"] > 15
        truth, run = await begin(rig, L)
        await rig.finish(L, 120)
        r = on_lines(L, rig)
        assert r["photos"] >= L.info["photos"] - r["lines"]
        assert truth.closest >= timing.LIVE_GAP, truth.closest


@pytest.mark.asyncio
async def test_one_drone_paused_in_a_crossing_is_waited_for():
    async with Rig("fast", 2, speedup=4) as rig:
        L = grid(rig)
        truth, run = await begin(rig, L)
        region = next(r for r in run.regions if r.s0 > 60)
        first, second = run.flyers[region.first], run.flyers[region.second]
        assert await wait_for(lambda: first.s > region.s0 - 8, 60)
        await rig.safety.pause({"type": "drones", "ids": [first.sysid]})
        # the other one stops short of the crossing, in AUTO, and says why
        assert await wait_for(lambda: second.held and rig.v(second.sysid).groundspeed < 0.3, 60), (second, rig.tasks.cross.status())
        assert rig.v(second.sysid).mode == AUTO and "gives way to" in rig.tasks.cross.status()[L.id]["note"]
        await asyncio.sleep(2)
        assert second.s < region.u0
        await rig.safety.resume({"type": "fleet"})
        await rig.finish(L, 120)
        on_lines(L, rig)
        assert truth.closest >= timing.LIVE_GAP - 1, truth.closest


@pytest.mark.asyncio
async def test_pause_and_resume_everybody():
    async with Rig("fast", 2, speedup=5) as rig:
        L = grid(rig)
        truth, run = await begin(rig, L)
        assert await wait_for(lambda: min(f.s for f in run.flyers.values()) > 100, 60)
        await rig.safety.pause({"type": "fleet"})
        assert await wait_for(lambda: all(rig.v(s).mode == LOITER and rig.v(s).groundspeed < 0.3 for s in rig.ids), 10)
        await asyncio.sleep(2)
        await rig.safety.resume({"type": "fleet"})
        await rig.finish(L, 120)
        on_lines(L, rig)
        assert truth.closest >= timing.LIVE_GAP, truth.closest


@pytest.mark.asyncio
async def test_a_drone_whose_link_is_lost_is_kept_clear_of():
    async with Rig("fast", 2, speedup=4) as rig:
        L = grid(rig)
        truth, run = await begin(rig, L)
        a, b = rig.ids
        assert await wait_for(lambda: run.flyers[a].s > 80, 60)
        back = rig.cut_link(a)
        assert await wait_for(lambda: not rig.v(a).connected, 5)
        t = run.flyers[a].t
        await asyncio.sleep(3)
        assert run.flyers[a].t > t + 6                             # still followed, as planned
        c = rig.sim.ctrl["copters"][a]
        assert math.dist(run.flyers[a].track.pos_at(run.flyers[a].t)[:2], run.frame.to_xy(*c.ll())) < 20
        await asyncio.sleep(3)
        back()
        await rig.finish(L, 120)
        assert truth.closest >= timing.LIVE_GAP, truth.closest


@pytest.mark.asyncio
async def test_a_pilot_takes_one_over_on_the_other_ones_line():
    async with Rig("fast", 2, speedup=4) as rig:
        L = grid(rig)
        truth, run = await begin(rig, L)
        region = next(r for r in run.regions if r.s0 > 60)
        first, second = run.flyers[region.first], run.flyers[region.second]
        assert await wait_for(lambda: first.s > region.s0 + 2, 60)
        rig.sim.ctrl["copters"][first.sysid].set_mode(LOITER)      # the RC switch
        assert await wait_for(lambda: first.phase == "off", 5) and rig.v(first.sysid).excluded
        assert await wait_for(lambda: second.held, 60)
        await asyncio.sleep(2)
        assert truth.closest >= timing.LIVE_GAP - 1, truth.closest
        rig.sim.ctrl["copters"][first.sysid].set_mode(6)           # the pilot brings it home
        assert await wait_for(lambda: not second.held, 40)
        assert await wait_for(lambda: L.status == "done", 120)
        assert truth.closest >= timing.LIVE_GAP - 1, truth.closest


@pytest.mark.asyncio
async def test_everybody_waits_for_the_last_one_and_sent_home_means_home():
    async with Rig("fast", 2, speedup=5) as rig:
        a, b = rig.ids
        L = rig.tasks.plan(kind="split", mission_type="Photo grid", area=[F.to_ll(*p) for p in FIELD], nofly=[], drones=rig.ids,
                           params={"cross": True, "altitude": 52, "heading": 0}, launch={"takeoff": "gap", "gap_s": 9})
        await rig.write(L)
        await rig.tasks.launch(L.id)
        cross = rig.tasks.cross
        early = L.drones[0]
        assert await wait_for(lambda: L.id in cross.runs and cross.runs[L.id].flyers[early].phase == "ready", 40)
        assert "1 of 2 in place" in cross.status()[L.id]["note"] and not cross.runs[L.id].started
        assert await wait_for(lambda: rig.v(early).task_state == "waiting for the others", 2)
        assert await wait_for(lambda: cross.runs[L.id].started, 40)
        assert await wait_for(lambda: all(f.phase == "flying" for f in cross.runs[L.id].flyers.values()), 20)
        await rig.tasks.abort(L.id)
        assert await wait_for(lambda: L.status == "done", 60)
        assert not rig.v(a).armed and not rig.v(b).armed
        assert await wait_for(lambda: not cross.runs, 2)            # let go of on the next tick


@pytest.mark.asyncio
async def test_never_started_flies_home_by_itself():
    async with Rig("fast", 2, speedup=5) as rig:
        L = grid(rig)
        for items in L.missions.values():
            next(i for i in items if i.kind == "start_hold").p1 = 5
        rig.tasks.cross.tick = lambda L: None                      # nobody gives the start
        await rig.write(L)
        await rig.tasks.launch(L.id)
        assert await wait_for(lambda: L.status == "done" and not any(rig.v(s).armed for s in rig.ids), 60)
        assert not any(v.photos for v in rig.core.vehicles.values())
        assert all(math.dist(F.to_xy(rig.v(s).lat, rig.v(s).lon), F.to_xy(*rig.v(s).home)) < 2 for s in rig.ids)


@pytest.mark.asyncio
async def test_a_simulation_reset_lets_go_of_the_timing():
    async with Rig("fast", 2, speedup=5) as rig:
        L = grid(rig)
        await rig.write(L)
        await rig.tasks.launch(L.id)
        cross = rig.tasks.cross
        assert await wait_for(lambda: L.id in cross.runs and cross.runs[L.id].started, 60)
        rig.tasks.forget(set(rig.ids))
        assert L.status == "saved" and L.id not in cross.status()
        assert await wait_for(lambda: not cross.runs, 2)
