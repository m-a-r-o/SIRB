"""Timed cross grid: the sums. Flights are in test_cross_flights.py and test_sitl_cross.py."""
import math

import numpy as np
import pytest

from swarmctl import planner as P
from swarmctl import timing as T
from swarmctl.crossgrid import track_of
from swarmctl.geo import LocalFrame
from swarmctl.missions import REGISTRY, load_plugins

load_plugins()
F = LocalFrame(-35.3632, 149.1652)
ll = lambda pts: [F.to_ll(*p) for p in pts]
CAMERA = dict(sensor_w=13.2, sensor_h=8.8, image_w=5472, image_h=3648, focal=8.8, min_interval=2)
SQUARE = [(-60, 60), (160, 60), (160, 220), (-60, 220)]
THIN = [(-250, 60), (250, 60), (250, 140), (-250, 140)]
ELL = [(-100, 60), (200, 60), (200, 160), (50, 160), (50, 300), (-100, 300)]


def layer(n=2, area=SQUARE, nofly=(), **p):
    drones = [P.DroneInfo(i + 1, F.to_ll(6 * i, 0), transit_alt=50 + 5 * i) for i in range(n)]
    p = {"cross": True, "camera": CAMERA, "altitude": 50, "speed": 5, "side_overlap": 60, "heading": 0, **p}
    return REGISTRY["Photo grid"](**p).plan_layer(kind="split", area=ll(area), nofly=[ll(z) for z in nofly], drones=drones)


def tracks(L):
    frame = LocalFrame(*L.area[0])
    return {s: track_of(L.missions[s], frame, L.info["timing"]["offsets"][str(s)]) for s in L.drones}


def test_time_along_a_leg_by_hand():
    # 100 m at 5 m/s, from and to 1.5 m/s at 2.5 m/s2: 1.4 s and 4.55 m at each end, then 90.9 m at 5 m/s
    leg = T.Leg((0, 0, 50), (0, 100, 50), 5.0)
    assert leg.dur == pytest.approx(2 * 1.4 + 90.9 / 5)
    y = leg.at(np.array([0, 1.4, 1.4 + 9.09, leg.dur]))[:, 1]
    assert y == pytest.approx([0, 4.55, 50, 100])
    assert T.Leg((0, 0, 20), (0, 0, 45), 5.0).dur == pytest.approx(10)          # climbing 25 m at 2.5 m/s


def test_track_goes_both_ways_between_time_and_distance():
    tr = T.Track([T.Leg((0, 0, 50), (0, 60, 50), 5), T.Leg((0, 60, 50), (0, 60, 50), 5, wait=4), T.Leg((0, 60, 50), (40, 60, 50), 5, item=9)])
    for t in (3.0, 10.0, tr.duration - 3):
        assert float(tr.t_at(tr.s_at(t))) == pytest.approx(t, abs=T.DT)
    assert tr.progress(9, (20, 61, 50)) == pytest.approx(80)
    assert tr.pos_at(tr.duration)[:2] == pytest.approx([40, 60], abs=0.1)


@pytest.mark.parametrize("n", [2, 3, 4, 5, 8])
@pytest.mark.parametrize("area,speed", [(SQUARE, 5), (THIN, 8), (ELL, 3)])
def test_every_crossing_is_timed_apart(n, area, speed):
    L = layer(n, area, speed=speed)
    tr = tracks(L)
    near, _, _ = T.closest(tr)
    assert near == pytest.approx(L.info["timing"]["gap_m"], abs=0.1)
    assert near >= T.gaps(speed)[0] - 1.5                    # 1.5 m: what the search can miss between two looks
    assert not L.warnings or "come within" not in " ".join(L.warnings)


@pytest.mark.parametrize("n", [2, 3, 5])
@pytest.mark.parametrize("nofly", [(), [[(0, 100), (40, 100), (40, 140), (0, 140)]]])
def test_the_same_lines_and_photos_as_when_each_flies_both(n, nofly):
    def lines(L):
        out = set()
        for items in L.missions.values():
            ends = [F.to_xy(i.lat, i.lon) for i in items if i.lane is not None]
            for a, b in zip(ends[::2], ends[1::2]):
                if math.dist(a, b) < 1:                      # a single photo beside a no-fly zone
                    continue
                axis = 0 if abs(a[0] - b[0]) < 0.1 else 1
                out.add((axis, round(a[axis])))
        return out
    a, b = layer(n, nofly=nofly), layer(n, nofly=nofly, passes="each")
    assert lines(a) == lines(b)
    assert a.info["photos"] == pytest.approx(b.info["photos"], abs=4)
    assert "timing" not in b.info


def test_two_drones_fly_one_direction_each():
    L = layer(2)
    way = {}
    for s, items in L.missions.items():
        p = [F.to_xy(i.lat, i.lon) for i in items if i.lane is not None]
        way[s] = {"north" if abs(a[0] - b[0]) < 0.1 else "east" for a, b in zip(p[::2], p[1::2])}
    assert sorted(map(tuple, way.values())) == [("east",), ("north",)]


def test_the_mission_holds_the_timing():
    L = layer(2)
    for s, items in L.missions.items():
        kinds = [i.kind for i in items]
        n = kinds.index("start_hold")
        assert kinds[n + 1] == "start_rtl" and items[n].p1 == 900 and items[n + 2].kind == "lane"
        assert all(0.8 <= i.p2 <= 5 for i in items if i.command == 178)             # never faster than asked
        assert (0, 0) != (items[n].lat, items[n].lon) and P.path_of(items, F.to_ll(0, 0))[-1][2] == 0
    slow = layer(2, trigger="time")
    for items in slow.missions.values():                                            # photos stay the same distance apart
        v = 5.0
        for i in items:
            v = i.p2 if i.command == 178 else v
            if i.command == 2000:
                assert i.p2 * v == pytest.approx(slow.info["photo_step"], abs=0.01)


def test_waits_are_counted_and_what_upsets_the_timing_is_refused():
    base, wait = layer(2), layer(2, commands=[{"when": "line_end", "command": 93, "p1": 3}])
    lines = max(s["lanes"] for s in wait.stats.values())
    assert wait.info["timing"]["duration_s"] >= base.info["timing"]["duration_s"] + 3 * (lines - 1) - 5
    assert T.closest(tracks(wait))[0] >= 15
    for c in ({"when": "line_start", "command": 178, "p2": 3}, {"when": "line_end", "command": 177, "p1": 1, "p2": 1}):
        L = layer(2, commands=[c])
        assert "timing" not in L.info and any("not flown together" in w for w in L.warnings)


def test_one_drone_flies_both_directions_as_before():
    d = [P.DroneInfo(1, F.to_ll(0, 0), transit_alt=50)]
    L = REGISTRY["Photo grid"](cross=True, camera=CAMERA, altitude=50).plan_layer(kind="individual", area=ll(SQUARE), nofly=[], drones=d)
    assert "timing" not in L.info and not any(i.kind == "start_hold" for i in L.missions[1])


# ---------------------------------------------------------------- who goes first
def cross(offset=6.0):
    """One drone north along x = 0, one east along y = 100, meeting in the middle 100 m along each."""
    a = T.Track([T.Leg((0, 0, 50), (0, 200, 50), 5, item=1)])
    b = T.Track([T.Leg((-100, 100, 50), (100, 100, 50), 5, item=1)], offset=offset)
    return {1: a, 2: b}


def test_region_by_hand():
    (r,) = T.regions(cross())
    assert (r.first, r.second) == (1, 2)
    assert (r.s0, r.s1, r.u0, r.u1) == pytest.approx((93, 107, 93, 107), abs=1)      # 8 m each side of the crossing
    assert not T.regions({1: cross()[1], 2: T.Track([T.Leg((-100, 100, 56), (100, 100, 56), 5)])})      # 6 m above


def fly(tr, regs, *, stop=None, lost=None, steps=1500, moved=None):
    """Both drones obeying allowed_pace every 0.25 s. stop: (drone, from, until) stands still.
    lost: this drone obeys nothing. Returns (closest, seconds until both are done, places)."""
    now = {s: T.Now(0.0, -t.offset) for s, t in tr.items()}
    near = math.inf
    for k in range(steps):
        clock = k * 0.25
        for s, n in now.items():
            if n.t < 0:
                n.t += 0.25
                continue
            still = stop and stop[0] == s and stop[1] <= clock < stop[2]
            n.lost = s == lost
            n.pace = 0.0 if still else 1.0 if n.lost else T.allowed_pace(s, now, tr, regs)[0]
            n.t = min(tr[s].duration, n.t + 0.25 * n.pace)
            n.s = float(tr[s].s_at(n.t))
        p = [tr[s].pos_at(max(n.t, 0)) for s, n in now.items()]
        near = min(near, math.dist(*p))
        if all(n.t >= tr[s].duration for s, n in now.items()):
            return near, clock
    return near, None


def test_on_time_nobody_slows_down():
    tr = cross()
    near, t = fly(tr, T.regions(tr))
    assert near > 17 and t == pytest.approx(tr[2].duration + 6, abs=0.6)


@pytest.mark.parametrize("offset", [0, 1, 6])
@pytest.mark.parametrize("stop", [(1, 5, 60), (1, 17, 60), (1, 19, 40), (1, 22, 60), (2, 10, 60), (2, 21, 60), (2, 25, 40)])
def test_a_late_drone_is_waited_for_and_both_finish(offset, stop):
    tr = cross(offset)
    near, t = fly(tr, T.regions(tr), stop=stop)
    assert near >= T.LIVE_GAP - 0.5 and t is not None


def test_the_linked_drone_gives_way_to_a_lost_one():
    tr = cross(2.0)                                          # planned too tight, and the second can't be told to wait
    near, t = fly(tr, T.regions(tr), lost=2, stop=(1, 5, 9))
    assert near >= T.LIVE_GAP - 0.5 and t is not None


@pytest.mark.parametrize("n", [2, 3, 5])
def test_random_delays_never_bring_drones_together_or_lock_them(n):
    """Whole plans, with each drone running up to 30% slow for stretches and stopping now and then."""
    import random
    L = layer(n)
    tr, rnd = tracks(L), random.Random(n)
    regs = T.regions(tr)
    for _ in range(3):
        now = {s: T.Now(0.0, 0.0) for s in tr}
        drag, near = {s: 1.0 for s in tr}, math.inf
        for k in range(8000):
            if k % 40 == 0:
                drag = {s: rnd.choice([1, 1, 0.9, 0.7, 0.0]) for s in tr}
            for s, m in now.items():
                if k * 0.25 >= tr[s].offset:
                    m.pace = T.allowed_pace(s, now, tr, regs)[0]
                    m.t = min(tr[s].duration, m.t + 0.25 * m.pace * drag[s])
                    m.s = float(tr[s].s_at(m.t))
            p = [tr[s].pos_at(m.t) for s, m in now.items() if m.t < tr[s].duration]
            for i, a in enumerate(p):
                for b in p[i + 1:]:
                    if abs(a[2] - b[2]) < T.LEVEL_GAP:
                        near = min(near, math.dist(a[:2], b[:2]))
            if not p:
                break
        assert not p, "still waiting for each other"
        assert near >= T.LIVE_GAP - 1.5, near
