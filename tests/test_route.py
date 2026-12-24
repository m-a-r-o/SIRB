"""Waypoint flights: planning, and the whole flight in the Fast simulator."""
import asyncio
import math
from types import SimpleNamespace

import pytest

from swarmctl import route as R
from swarmctl.missions import load_plugins, REGISTRY
from swarmctl.planner import DroneInfo
from swarmctl.vehicle import AUTO, GUIDED, LOITER, RTL

from .flying import F, Rig, ll, wait_for

load_plugins()
PHOTOS = [{"command": 206, "p1": 10, "p3": 1}]
STOP = [{"command": 206, "p1": 0}]
ROUTE = [(0, 40, {"actions": PHOTOS}), (0, 90), (50, 90, {"actions": STOP, "wait": 3}), (50, 60)]


def plan(points, slots=None, nofly=(), homes=None, **params):
    homes = homes or {1: (0, 0), 2: (6, 0), 3: (12, 0)}
    pts = [{**dict(zip(("lat", "lon"), F.to_ll(*p[:2]))), **(p[2] if len(p) > 2 else {})} for p in points]
    m = REGISTRY["Waypoints"](points=pts, altitude=20, offsets=slots or {2: [8, -8, 0], 3: [-8, -8, 0]}, **params)
    return m.plan_layer(kind="route", area=[], nofly=[ll(z) for z in nofly],
                        drones=[DroneInfo(s, F.to_ll(*h)) for s, h in homes.items()])


# ------------------------------------------------------------------ planning
def test_items_are_in_the_order_they_happen():
    L = plan([(0, 40, {"actions": PHOTOS, "speed": 4}), (0, 90, {"speed": 6, "wait": 5}), (50, 90)])
    assert [(i.command, i.kind) for i in L.missions[1]] == [
        (16, "route"), (206, "command"), (178, "speed"), (16, "route"), (93, "wait"),
        (178, "speed"), (16, "route"), (206, "camera"), (17, "hold")]
    assert L.missions[1][-1].alt == 20 and L.missions[2] == [] and L.info["leader"] == 1


def test_slots_face_the_first_leg():
    right, fwd, up = 8, -4, 2
    assert R.turned((right, fwd, up), 0) == pytest.approx((8, -4, 2))        # north: right is east
    assert R.turned((right, fwd, up), 90) == pytest.approx((-4, -8, 2))      # east: right is south
    L = plan([(0, 40), (60, 40)], {2: [8, 0, 0], 3: [-8, 0, 0]})
    assert L.info["slots"]["2"] == pytest.approx([0, -8, 0], abs=1e-3)


def test_forming_heights_keep_four_metres_and_the_final_order():
    assert R.forming_heights({1: 20, 2: 20, 3: 22, 4: 40}) == {1: 20, 2: 24, 3: 28, 4: 40}


def test_landing_order():
    homes = {1: (0, 0), 2: (6, 0), 3: (12, 0)}
    assert R.landing_order({1: (100, 0, 20), 2: (108, 0, 20), 3: (92, 0, 20)}, homes, 1) == [2, 3, 1]
    assert R.landing_order({1: (100, 0, 20), 2: (100, 0, 24), 3: (100, 0, 28)}, homes, 1) == [3, 2, 1]   # stacked: top first
    assert R.landing_order({1: (6, 0, 20), 2: (0, 0, 20), 3: (40, 0, 20)}, homes, 1) is None             # the leader waits on 2's spot


@pytest.mark.parametrize("points,slots,nofly,why", [
    ([(0, 40)], None, (), "at least two points"),
    ([(0, 40), (0, 40.2)], None, (), "same place"),
    ([(0, 40), (0, 90)], {2: [1, 1, 0], 3: [-8, 0, 0]}, (), "less than 3 m apart"),
    ([(0, 40), (0, 90)], {2: [8, 0, -17], 3: [-8, 0, 0]}, (), "puts Drone 2 at 3 m"),
    ([(0, 40), (0, 90, {"alt": 130})], None, (), "Heights must be"),
    ([(0, 40), (0, 90, {"actions": [{"command": 21}]})], None, (), "can't land during a route"),
    ([(0, 40), (0, 90, {"actions": [{"command": 177, "p1": 9, "p2": 1}]})], None, (), "no point 9"),
    ([(0, 40), (0, 90), (50, 90)], None, [[(10, 60), (30, 60), (30, 70), (10, 70)]], "Drone 2 into a no-fly zone"),
    ([(0, 40), (6, 0)], {2: [9, 0, 0], 3: [-9, 0, 0]}, (), "ends over the launch spots"),
])
def test_refusals(points, slots, nofly, why):
    with pytest.raises(ValueError, match=why):
        plan(points, slots, nofly)


def test_goes_round_a_no_fly_zone_on_the_way_to_the_first_point():
    L = plan([(0, 120), (0, 160)], nofly=[[(-10, 50), (10, 50), (10, 70), (-10, 70)]])
    assert L.info["approach"]


def test_commands_between_two_reports_follow_repeats():
    L = plan([(0, 40), (0, 90, {"actions": [{"command": 203, "x": 1}, {"command": 177, "p1": 1, "p2": 2}]}), (50, 90)])
    it = L.missions[1]
    assert [i.command for i in it] == [16, 178, 16, 203, 177, 16, 17] and it[4].p1 == 1
    assert [i.command for i in R.passed(it, 3, 1)] == [203]          # went back
    assert [i.command for i in R.passed(it, 3, 6)] == [203, 177]     # went on


# ------------------------------------------------------------------ flights
class Watch:
    """Records how close drones get while two are in the air."""

    def __init__(self, rig):
        self.rig, self.closest, self.order, self.landing = rig, math.inf, [], 0
        self.task = asyncio.ensure_future(self.run())

    async def run(self):
        up = set()
        while True:
            c = self.rig.sim.ctrl["copters"] if self.rig.engine == "fast" else None
            at = {}
            for s in self.rig.ids:
                v = self.rig.v(s)
                if v.airborne and v.lat is not None and v.alt > 1:
                    at[s] = (*F.to_xy(*c[s].ll()), c[s].z) if c else (*F.to_xy(v.lat, v.lon), v.alt)
            ids = list(at)
            for i, a in enumerate(ids):
                for b in ids[i + 1:]:
                    self.closest = min(self.closest, math.dist(at[a], at[b]))
            now = {s for s in self.rig.ids if self.rig.v(s).armed}
            self.order += sorted(up - now)
            up = now
            self.landing = max(self.landing, sum(self.rig.v(s).mode_name == "LAND" and self.rig.v(s).armed for s in self.rig.ids))
            await asyncio.sleep(0.05)


def at_home(rig):
    return [math.dist(F.to_xy(rig.v(s).lat, rig.v(s).lon), (6.0 * i, 0)) for i, s in enumerate(rig.ids)]


async def reach(rig, L, phase, timeout=90):
    ok = await wait_for(lambda: (r := rig.routes.runs.get(L.id)) and r.phase == phase, timeout, 0.05)
    r = rig.routes.runs.get(L.id)
    assert ok, (r and r.status(), L.status, [(v.sysid, v.mode_name, v.alt, v.excluded, v.task_state) for v in rig.core.vehicles.values()],
                [e["text"] for e in list(rig.core.events)[-8:]])


@pytest.mark.asyncio
@pytest.mark.parametrize("n", [1, 3, 5])
async def test_whole_flight(n):
    # 3x, not 5x: AUTO is confirmed by the next heartbeat, up to 1 s of real time later, and only then do the
    # followers' cameras start. At 5x that is up to 25 m of flight and costs them 2-3 of the photos counted below.
    async with Rig("fast", n, speedup=3) as rig:
        L = rig.route(ROUTE, photos_by="swarm")
        w = Watch(rig)
        await rig.write(L)
        assert {s: len(m) for s, m in L.missions.items()}[1] > 0
        await rig.tasks.launch(L.id)
        await reach(rig, L, "flying the route")
        assert rig.v(1).mode == AUTO and all(rig.v(s).mode == GUIDED for s in rig.ids[1:])
        await rig.finish(L, 150)
        await asyncio.sleep(0.2)                        # let it see the last landing
        w.task.cancel()
        assert w.closest >= 3 and w.landing == 1 and w.order[-1] == 1 and len(w.order) == n
        assert max(at_home(rig)) < 1.5
        for s in rig.ids:                               # 100 m of photos, one every 10 m
            assert 9 <= len(rig.v(s).photos) <= 13, (s, len(rig.v(s).photos))
            assert rig.sim.ctrl["copters"][s].cam_dist == 0


@pytest.mark.asyncio
async def test_leader_only_photos():
    async with Rig("fast", 3, speedup=5) as rig:
        L = rig.route(ROUTE, photos_by="leader")
        await rig.fly(L, 90)
        assert len(rig.v(1).photos) >= 9 and not rig.v(2).photos and not rig.v(3).photos


@pytest.mark.asyncio
async def test_pause_and_resume_the_swarm():
    async with Rig("fast", 3, speedup=5) as rig:
        L = rig.route(ROUTE, photos_by="swarm")
        w = Watch(rig)
        await rig.write(L)
        await rig.tasks.launch(L.id)
        await reach(rig, L, "flying the route")
        assert await wait_for(lambda: all(len(rig.v(s).photos) >= 2 for s in rig.ids), 20)
        await rig.safety.pause({"type": "fleet"})
        c = rig.sim.ctrl["copters"]
        assert await wait_for(lambda: all(c[s].cam_dist == 0 for s in rig.ids), 8)
        assert all(rig.v(s).mode == LOITER for s in rig.ids)
        n = [len(c[s].photos) for s in rig.ids]
        await asyncio.sleep(1.5)
        assert [len(c[s].photos) for s in rig.ids] == n
        await rig.safety.resume({"type": "fleet"})
        assert await wait_for(lambda: all(c[s].cam_dist == 10 for s in rig.ids), 8)
        await rig.finish(L, 90)
        await asyncio.sleep(0.2)                        # let it see the last landing
        w.task.cancel()
        assert w.closest >= 3 and max(at_home(rig)) < 1.5


@pytest.mark.asyncio
@pytest.mark.parametrize("how", ["pilot", "lost"])
async def test_losing_the_leader(how):
    async with Rig("fast", 3, speedup=5) as rig:
        L = rig.route([(0, 40), (0, 400)], photos_by="swarm")
        await rig.write(L)
        await rig.tasks.launch(L.id)
        await reach(rig, L, "flying the route")
        c = rig.sim.ctrl["copters"]
        if how == "pilot":
            c[1].set_mode(LOITER)
        else:
            for l in c[1].links:
                l.mute = l.send
                l.send = lambda m: None
        await reach(rig, L, "waiting for you", 30)
        assert all(rig.v(s).mode == GUIDED and rig.v(s).airborne for s in (2, 3)) and not rig.behaviors.active()
        await asyncio.sleep(1)
        assert all(rig.v(s).groundspeed < 0.5 for s in (2, 3))
        if how == "lost":
            for l in c[1].links:
                l.send = l.mute
            assert await wait_for(lambda: rig.v(1).connected, 5)
        rig.routes.land(L.id)
        assert await wait_for(lambda: not rig.v(2).armed and not rig.v(3).armed, 60)
        if how == "pilot":                             # never commanded again
            assert rig.v(1).mode == LOITER and rig.v(1).airborne
        assert await wait_for(lambda: L.status == "done", 60)
        assert max(at_home(rig)[1:]) < 1.5


@pytest.mark.asyncio
async def test_pilot_takes_a_follower():
    async with Rig("fast", 3, speedup=6) as rig:
        L = rig.route(ROUTE)
        await rig.write(L)
        await rig.tasks.launch(L.id)
        await reach(rig, L, "flying the route")
        rig.sim.ctrl["copters"][3].set_mode(LOITER)
        assert await wait_for(lambda: L.status == "done", 90)
        assert rig.v(3).mode == LOITER and rig.v(3).airborne and "pilot" in rig.v(3).excluded
        assert max(at_home(rig)[:2]) < 1.5


@pytest.mark.asyncio
async def test_stop_sends_everyone_home():
    async with Rig("fast", 3, speedup=6) as rig:
        L = rig.route(ROUTE, photos_by="swarm")
        await rig.write(L)
        await rig.tasks.launch(L.id)
        await reach(rig, L, "flying the route")
        await asyncio.sleep(1)
        await rig.tasks.abort(L.id)
        assert all(rig.v(s).mode == RTL for s in rig.ids)
        assert await wait_for(lambda: L.status == "done", 90)
        assert all(rig.sim.ctrl["copters"][s].cam_dist == 0 for s in rig.ids) and not rig.behaviors.active()


@pytest.mark.asyncio
async def test_a_failed_take_off_leaves_the_others_hovering_to_land():
    async with Rig("fast", 3, speedup=5) as rig:
        L = rig.route(ROUTE)
        await rig.write(L)
        real = rig.flight.takeoff

        async def takeoff(scope, alt, **k):
            return {"result": {3: "arming refused"}, "skipped": {}} if scope["ids"] == [3] else await real(scope, alt, **k)
        rig.flight.takeoff = takeoff
        await rig.tasks.launch(L.id)
        await reach(rig, L, "waiting for you", 40)
        assert "Drone 3" in rig.routes.runs[L.id].note and rig.v(1).airborne and rig.v(2).airborne
        rig.routes.land(L.id)
        assert await wait_for(lambda: L.status == "done", 60) and not rig.v(1).armed


@pytest.mark.asyncio
async def test_stopped_while_forming_up_waits_for_continue():
    """The formation can stop on the way to its slots when two drones get too close. The leader waits, the plan
    says why, and Continue carries on. The formation is a stand-in, so this holds whichever version is installed."""
    async with Rig("fast", 3, speedup=5) as rig:
        L = rig.route(ROUTE, photos_by="leader")
        await rig.write(L)
        await rig.tasks.launch(L.id)
        routes = rig.tasks.flyers["Waypoints"]
        assert await wait_for(lambda: routes.runs[L.id].behavior, 40)
        run = rig.behaviors.runs[routes.runs[L.id].behavior]
        real = run.behavior

        class Stuck:
            forming, change = True, SimpleNamespace(state="frozen", reason="#2 and #3 too close")

            def form_up(self, swarm):
                run.behavior = real
                return {"started": True}

            def __getattr__(self, k):
                return getattr(real, k)
        run.behavior = Stuck()
        assert routes.status()[L.id]["can_continue"] and "too close" in routes.status()[L.id]["note"]
        await asyncio.sleep(4)
        assert routes.runs[L.id].phase == "forming up" and rig.v(1).mode == GUIDED
        routes.carry_on(L.id)
        assert not routes.status()[L.id]["can_continue"]
        with pytest.raises(ValueError, match="not waiting"):
            routes.carry_on(L.id)
        await rig.finish(L, 90)
        assert max(at_home(rig)) < 1.5
