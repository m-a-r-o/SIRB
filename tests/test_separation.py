"""Forming up after Start, and changing a running formation's shape. The flights use the real Formation behavior on drones with
position error, radio delay and limited acceleration, and check where the drones really are."""
import itertools
import math
import random
import time
from types import SimpleNamespace

import pytest

from swarmctl.behaviors import BehaviorRun
from swarmctl.behaviors.formation import Formation
from swarmctl.behaviors.shapes import SHAPES, slots
from swarmctl.geo import LocalFrame, offset_ll
from swarmctl.separation import (HARD_MIN_M, Drone, Refused, Transition, assign, closest_approach, plan,
                                 safe_gap, stop_closing)
from swarmctl.vehicle import GUIDED, LOITER, Vehicle

HOME = (-35.3632, 149.1652)
LEADER = Drone(1, (0, 0, 0))
CHANGES = list(itertools.permutations(SHAPES, 2))


# ---------------------------------------------------------------- the geometry
def test_assignment_has_the_lowest_total():
    rng = random.Random(1)
    for n in range(1, 7):
        a = [(rng.uniform(-20, 20), rng.uniform(-20, 20), 0) for _ in range(n)]
        b = [(rng.uniform(-20, 20), rng.uniform(-20, 20), 0) for _ in range(n)]
        cost = lambda order: sum(math.dist(a[i], b[k]) ** 2 for i, k in enumerate(order))
        got = assign(a, b)
        assert sorted(got) == list(range(n))
        assert cost(got) == pytest.approx(min(map(cost, itertools.permutations(range(n)))))


def test_closest_approach_matches_brute_force():
    rng = random.Random(2)
    for _ in range(300):
        p, v = [tuple(rng.uniform(-r, r) for _ in range(3)) for r in (10, 4)]
        bias = rng.choice([0, rng.uniform(-4, 4)])
        brute = min(math.dist((0, 0, 0), (p[0] + v[0] * t, p[1] + v[1] * t, p[2] + v[2] * t + bias * k / 40))
                    for t in [5 * i / 400 for i in range(401)] for k in range(41 if bias else 1))
        got = closest_approach(p, v, 5, bias)
        assert got <= brute + 1e-9 and got == pytest.approx(brute, abs=0.12)


def test_no_setting_goes_below_one_metre():
    assert safe_gap(0) == safe_gap(-5) == HARD_MIN_M == 1.0
    assert safe_gap(float("nan")) == 2.0
    p = plan([Drone(2, (8, 0, 0))], [(-8, 0, 0)], [LEADER], speed=2, gap=0.1)
    assert p.gap >= 1.0
    assert Transition(p, catch_up=3, gap=0).gap == 1.0
    assert stop_closing(Drone(2, (3, 0, 0)), (-3, 0, 0), [LEADER], gap=0) == (0, 0, 0)


@pytest.mark.parametrize("n", range(1, 10))
def test_every_shape_keeps_its_spacing(n):
    for shape, spacing in itertools.product(SHAPES, (3, 8)):
        places = [(0, 0), *slots(shape, n, spacing)]
        assert len(places) == n + 1
        assert min(math.dist(a, b) for a, b in itertools.combinations(places, 2)) >= spacing - 1e-6, shape


def test_everyone_starts_and_finishes_together_within_speed():
    p = plan([Drone(2, (8, 0, 0)), Drone(3, (-8, 0, 3))], [(30, -8, 0), (-8, -9, 0)], [LEADER], speed=2)
    assert not p.by_height
    ts = [p.duration * i / 200 for i in range(201)]
    for i in (2, 3):
        a, b = p.at(0)[i][0], p.end[i]
        share = [math.dist(a, p.at(t)[i][0]) / math.dist(a, b) for t in ts]
        assert share == pytest.approx([p.at(t)[5 - i][0] and math.dist(p.at(0)[5 - i][0], p.at(t)[5 - i][0])
                                       / math.dist(p.at(0)[5 - i][0], p.end[5 - i]) for t in ts])
        assert max(math.hypot(*p.at(t)[i][1]) for t in ts) <= 2 + 1e-9


def test_crossing_the_leader_goes_by_height_and_returns():
    p = plan([Drone(2, (8, 0, 0))], [(-8, 0, 0)], [LEADER], speed=2)
    assert p.by_height and p.gap >= 2 and p.end[2] == (-8, 0, 0)
    kinds = [(math.hypot(*leg.move[2][:2]) > 0, abs(leg.move[2][2]) > 0) for leg in p.legs]
    assert kinds == [(False, True), (True, False), (False, True)]


def test_heights_that_may_be_wrong_are_not_trusted():
    # 3 m apart by one reading, level by the other: not enough to cross the leader
    p = plan([Drone(2, (8, 0, 3), bias=-3)], [(-8, 0, 3)], [LEADER], speed=2)
    assert p.by_height and p.legs[1].start[2][2] >= 5


def test_refusal_names_the_drones():
    # no room above or below to pass the leader
    with pytest.raises(Refused) as e:
        plan([Drone(2, (8, 0, 0))], [(-8, 0, 0)], [LEADER], speed=2, floor=-1, ceiling=1)
    assert (e.value.conflicts[0].a, e.value.conflicts[0].b) == (2, 1)
    # a drone outside the formation hovers on the destination
    with pytest.raises(Refused) as e:
        plan([Drone(2, (8, 0, 0))], [(8, -8, 0)], [LEADER, Drone(9, (8, -8, 0.5))], speed=2)
    assert {e.value.conflicts[0].a, e.value.conflicts[0].b} == {2, 9}


def test_actual_positions_are_used():
    # the slots are fine but drone 2 is really next to drone 3's path
    slot = [(8, -8, 0), (-8, -8, 0)]
    planned = plan([Drone(2, (8, 0, 0)), Drone(3, (-8, 0, 0))], slot, [LEADER], speed=2)
    actual = plan([Drone(2, (-5, -4, 0)), Drone(3, (-8, 0, 0))], slot, [LEADER], speed=2)
    assert planned.gap > actual.gap >= 2


# ---------------------------------------------------------------- flights
class Copter:
    """Follows position and velocity targets with a lag, limited speed and limited acceleration."""

    def __init__(self, sysid, pos, rng, error):
        self.id, self.pos, self.vel = sysid, list(pos), [0.0, 0.0, 0.0]
        self.rng = rng
        self.offset = [rng.uniform(-error, error) for _ in range(3)]    # steady GPS error
        self.jitter = error / 4
        self.inbox, self.outbox = [], []
        self.target = None
        self.obeys = True
        self.reports = True
        self.next_report = rng.uniform(0, 0.25)

    def step(self, now, dt):
        while self.inbox and self.inbox[0][0] <= now:
            _, pos, vel = self.inbox.pop(0)
            if self.obeys:
                self.target = [now, pos, vel]
        want = [0.0, 0.0, 0.0]
        if self.target and self.obeys:
            t, pos, vel = self.target
            want = [v + 0.7 * (p + v * (now - t) - x - o) for p, v, x, o in zip(pos, vel, self.pos, self.offset)]
            flat = math.hypot(*want[:2])
            if flat > 8:
                want[:2] = [w * 8 / flat for w in want[:2]]
            want[2] = max(-1.5, min(2.5, want[2]))
        change = [(w - v) / 0.4 for w, v in zip(want, self.vel)]
        size = math.hypot(*change)
        if size > 2.5:
            change = [c * 2.5 / size for c in change]
        self.vel = [v + c * dt for v, c in zip(self.vel, change)]
        self.pos = [x + v * dt for x, v in zip(self.pos, self.vel)]


class Flight:
    """A formation in the air on its own clock. Distances are measured between true positions."""

    def __init__(self, monkeypatch, n, shape="v", spacing=8.0, seed=0, error=0.4, delay=0.2, up=None, extra=(),
                 places=None, **params):
        self.now = 1000.0
        monkeypatch.setattr(time, "monotonic", lambda: self.now)
        self.rng = random.Random(seed)
        self.delay = delay
        self.frame = LocalFrame(*HOME)
        self.events = []
        self.closest = math.inf
        self.commanded = []
        offsets = {i + 2: (*s, (up or {}).get(i + 2, 0.0)) for i, s in enumerate(slots(shape, n - 1, spacing))}
        self.copters = {1: Copter(1, (0, 0, 20), self.rng, error)}
        for i, (r, f, u) in offsets.items():
            self.copters[i] = Copter(i, (places or {}).get(i, (r, f, 20 + u)), self.rng, error)
        for i, pos in extra:
            self.copters[i] = Copter(i, pos, self.rng, error)
        self.vehicles = {}
        for i, c in self.copters.items():
            v = self.vehicles[i] = Vehicle(i, mode=GUIDED, armed=True, landed_state=2, landed_time=self.now,
                                            last_heartbeat=self.now, gps_fix=3)
            self.report(c, v)
        core = SimpleNamespace(vehicles=self.vehicles, goto=self.goto,
                               event=lambda level, text, sysid=None: self.events.append((level, text)))
        self.behavior = Formation(**params)
        self.run = BehaviorRun(SimpleNamespace(core=core), self.behavior, 1, list(offsets), offsets)
        self.run.state, self.run.layout = "running", {"shape": shape, "spacing": spacing}
        self.behavior.setup(self.run)
        if places is None:
            self.behavior.change = None         # already in formation
        self.speed = self.pace = self.heading = self.turning = 0.0
        self.ticks = 0

    def goto(self, sysid, lat, lon, alt, vel, yaw):
        self.commanded.append(sysid)
        self.copters[sysid].inbox.append((self.now + self.delay, (*self.frame.to_xy(lat, lon), alt),
                                          (vel[1], vel[0], -vel[2])))

    def report(self, c, v):
        """What the ground station hears: old, and a little wrong."""
        e, n, u = [x + o + self.rng.gauss(0, c.jitter) for x, o in zip(c.pos, c.offset)]
        sample = (*offset_ll(*HOME, n, e), u, [x + self.rng.gauss(0, 0.08) for x in c.vel],
                  getattr(self, "heading", 0.0))
        c.outbox.append((self.now + (self.delay if v.lat is not None else -1), sample))
        self.deliver(c, v)

    def deliver(self, c, v):
        while c.outbox and c.outbox[0][0] <= self.now:
            _, (v.lat, v.lon, v.alt, (v.vy, v.vx, up), v.heading) = c.outbox.pop(0)
            v.vz, v.amsl = -up, v.alt + 500
            v.pos_time = v.last_heard = self.now

    def fly(self, seconds, until=None):
        dt = 0.05
        for _ in range(round(seconds / dt)):
            self.now += dt
            self.ticks += 1
            self.heading = (self.heading + self.turning * dt) % 360
            h = math.radians(self.heading)
            self.pace += max(-1.0 * dt, min(1.0 * dt, self.speed - self.pace))
            lead = self.copters[1]
            lead.target = [self.now, [p + o for p, o in zip(lead.pos[:2] + [20], lead.offset)],
                           (self.pace * math.sin(h), self.pace * math.cos(h), 0)]
            for i, c in self.copters.items():
                c.step(self.now, dt)
                v = self.vehicles[i]
                if c.reports:
                    v.last_heartbeat = v.landed_time = self.now
                    if self.now >= c.next_report:
                        c.next_report = self.now + (0.1 if i == 1 else 0.25)
                        self.report(c, v)
                    self.deliver(c, v)
            self.closest = min(self.closest, *(math.dist(a.pos, b.pos) for a, b in
                                               itertools.combinations(self.copters.values(), 2)))
            if self.ticks % 2 == 0:
                self.behavior.tick(self.run, 2 * dt)
            if until and until():
                return True
        return until is None

    def change(self, shape, **kw):
        self.closest = math.inf         # measured from here on
        return self.behavior.change_shape(self.run, shape, **kw)

    @property
    def frozen(self):
        return bool(self.behavior.change and self.behavior.change.state == "frozen")

    def arrived(self):
        return self.behavior.change is None or self.behavior.change.arrived


MOTION = [(5, 0), (3, 6), (0, 0), (4, -8)]        # leader's speed, m/s, and turn, degrees a second


@pytest.mark.parametrize("spacing", [8.0, 4.0])
@pytest.mark.parametrize("n", range(2, 11))
def test_every_shape_to_every_other(n, spacing, monkeypatch):
    """All 72 changes, with the leader flying straight, turning both ways and hovering."""
    worst, froze = math.inf, 0
    for k, (a, b) in enumerate(CHANGES):
        f = Flight(monkeypatch, n, a, spacing, seed=1000 * n + k)
        f.speed, f.turning = MOTION[k % 4]
        f.fly(10)
        r = f.change(b)
        assert r["started"], (a, b, r["problems"])
        f.fly(120, lambda: f.arrived() or f.frozen)
        froze += f.frozen
        f.fly(5)
        worst = min(worst, f.closest)
        assert f.closest >= HARD_MIN_M, (a, b, f.closest)
        for _ in range(3):      # being careful is allowed; staying stuck is not
            if not f.frozen:
                break
            f.speed = f.turning = 0
            f.fly(8)
            worst = min(worst, f.closest)
            assert f.change(b)["started"], (a, b)
            f.fly(120, lambda: f.behavior.change is None or f.frozen)
        f.turning = 0
        assert f.fly(120, lambda: f.behavior.change is None), (a, b, f.events)
        worst = min(worst, f.closest)
        assert worst >= HARD_MIN_M, (a, b, worst)
        assert f.run.layout["shape"] == b
        assert sorted(o[:2] for o in f.run.offsets.values()) == sorted(slots(b, n - 1, spacing))
    assert froze <= (4 if spacing == 8 else 20), froze
    print(f"{n} drones, {spacing:g} m: smallest actual distance {worst:.2f} m, {froze} of {len(CHANGES)} froze")


def test_each_drone_keeps_its_own_height(monkeypatch):
    f = Flight(monkeypatch, 4, "v", up={2: 3.0, 3: 0.0, 4: 6.0})
    assert f.change("echelon_left")["started"] and f.fly(90, f.arrived)
    assert {i: o[2] for i, o in f.run.offsets.items()} == {2: 3.0, 3: 0.0, 4: 6.0}


def test_preview_moves_nobody(monkeypatch):
    f = Flight(monkeypatch, 4)
    r = f.change("line", commit=False)
    assert not r["started"] and not r["problems"] and f.behavior.change is None
    assert sorted(p["sysid"] for p in r["paths"]) == [2, 3, 4]


def mid_change(monkeypatch, **kw):
    f = Flight(monkeypatch, 6, "v", seed=5, **kw)
    f.speed, f.turning = 4, 5
    f.fly(10)
    assert f.change("column")["started"]
    f.fly(6)
    assert 0.1 < f.behavior.change.progress < 0.9
    return f


def test_drone_dropping_out_freezes_the_rest(monkeypatch):
    f = mid_change(monkeypatch)
    lost = f.copters[4]
    lost.obeys = False                      # the pilot switches it to LOITER: it stops where it is
    f.vehicles[4].mode, f.vehicles[4].excluded = LOITER, "LOITER by pilot or failsafe"
    f.commanded.clear()
    f.run.drop(4, f.vehicles[4].excluded)
    assert f.frozen and "#4" in f.behavior.change.reason
    assert any(level == "warn" and "frozen" in text for level, text in f.events)
    at = f.behavior.change.progress
    f.fly(40)
    assert 4 not in f.commanded and {2, 3, 5, 6} <= set(f.commanded)
    assert f.frozen and f.behavior.change.progress == at        # never restarts by itself
    assert f.closest >= HARD_MIN_M, f.closest
    # the others can still change, around the drone that left
    f.speed = f.turning = 0
    f.fly(8)
    r = f.change("line")
    assert r["started"], r
    assert f.fly(90, f.arrived) and 4 not in f.commanded and f.closest >= HARD_MIN_M


def test_takeover_is_obeyed_before_the_engine_notices(monkeypatch):
    f = mid_change(monkeypatch)
    f.copters[3].obeys = False
    f.vehicles[3].mode, f.vehicles[3].excluded = LOITER, "LOITER by pilot or failsafe"
    f.commanded.clear()
    f.fly(5)
    assert f.frozen and 3 not in f.commanded


def test_stale_position_and_lost_link_freeze(monkeypatch):
    f = mid_change(monkeypatch)
    f.copters[5].reports = False
    f.fly(1.2)
    assert not f.frozen
    f.fly(1.2)
    assert f.frozen and f.behavior.change.reason == "#5 has a stale position"
    f.commanded.clear()
    f.fly(10)
    assert 5 not in f.commanded and f.closest >= HARD_MIN_M
    assert "#5 lost its link" in f.change("line")["problems"][0]


def test_pause_freezes_at_once(monkeypatch):
    f = mid_change(monkeypatch)
    f.vehicles[2].paused, f.vehicles[2].mode, f.copters[2].obeys = True, LOITER, False
    f.behavior.on_pause(f.run, [2])
    assert f.frozen and f.behavior.change.reason == "#2 paused"
    f.commanded.clear()
    f.fly(10)
    assert 2 not in f.commanded and f.closest >= HARD_MIN_M


def test_leader_position_lost_freezes(monkeypatch):
    f = mid_change(monkeypatch)
    f.behavior.on_leader_lost(f.run)
    assert f.frozen


def test_runaway_follower_freezes_before_it_gets_close(monkeypatch):
    """One drone is blown towards the leader."""
    f = mid_change(monkeypatch)
    f.copters[2].obeys = False
    step = f.copters[2].step

    def blown(now, dt):
        step(now, dt)
        c, lead = f.copters[2], f.copters[1]
        apart = math.dist(c.pos, lead.pos)
        c.vel = [v + 1.5 * (b - a) / apart for a, b, v in zip(c.pos, lead.pos, lead.vel)]
        c.pos = [x + v * dt for x, v in zip(c.pos, c.vel)]
    f.copters[2].step = blown
    assert f.fly(20, lambda: f.frozen)
    assert f.behavior.change.reason == "#2 and #1 heading below 2 m" and f.closest > 2


def test_outside_drone_stops_a_change_and_refuses_the_next(monkeypatch):
    """Another drone flies into the area during the change, then hovers on a slot."""
    f = Flight(monkeypatch, 3, "line", extra=[(9, (-8, 30, 20))])
    f.copters[9].target = [f.now, (-8, 30, 20), (0, 0, 0)]
    f.fly(1)
    assert f.change("column")["started"]
    f.fly(0.5)
    f.copters[9].target = [f.now, (0, -8, 20), (0, 0, 0)]
    f.copters[9].pos[1] = -20
    f.fly(1)
    f.fly(60, lambda: f.frozen)
    assert f.frozen and "#9" in f.behavior.change.reason
    f.fly(20)
    assert 9 not in f.commanded and f.closest >= HARD_MIN_M
    r = f.change("column")
    assert not r["started"] and 9 in r["conflicts"] and "#9" in r["problems"][0]


def test_refused_change_commands_nothing_new(monkeypatch):
    # a ceiling just above and a floor just below: no room to pass the leader by height
    f = Flight(monkeypatch, 2, "column", min_alt=19.5)
    monkeypatch.setattr("swarmctl.behaviors.formation.MAX_ALT", 20.8)
    f.fly(2)
    before = dict(f.run.offsets)
    f.run.offsets[2] = (0.0, -8.0, 0.0)
    f.copters[2].pos[:2] = [-0.2, 8.0]      # it is really in front of the leader
    f.fly(0.5)
    r = f.change("column")
    assert not r["started"] and r["conflicts"] == [1, 2] and "No safe path" in r["problems"][0]
    assert f.behavior.change is None and f.run.offsets == before


def test_mission_runs_keep_their_shape(monkeypatch):
    f = Flight(monkeypatch, 3)
    f.run.mission = "plan-1"
    assert not f.change("line")["started"] and f.behavior.live(f.run) == {}


# ---------------------------------------------------------------- forming up after Start
def row(rng, n, apart):
    """Followers hovering in a line on both sides of the leader, as after taking off, in random order."""
    spots = [apart * (k // 2 + 1) * (1 if k % 2 else -1) for k in range(n - 1)]
    rng.shuffle(spots)
    return {i + 2: (x, 0.0, 20.0) for i, x in enumerate(spots)}


def form(f, seconds=240):
    f.closest = math.inf
    f.fly(seconds, lambda: not f.behavior.forming or f.frozen)


def persist(f, tries=8):
    """Press Continue after every freeze."""
    form(f)
    worst, freezes = f.closest, 0
    while f.frozen and freezes < tries:
        freezes += 1
        f.fly(8)
        worst = min(worst, f.closest)
        assert f.behavior.form_up(f.run)["started"]
        form(f)
        worst = min(worst, f.closest)
    f.closest = worst
    return freezes


def in_place(f):
    lead = f.copters[1].pos
    return all(math.dist(f.copters[i].pos, [a + b for a, b in zip(lead, o)]) < 2.5 for i, o in f.run.offsets.items())


def test_two_drones_on_the_wrong_sides(monkeypatch):
    """Blue belongs on the right and green on the left, but they took off the other way round."""
    f = Flight(monkeypatch, 3, "v", places={2: (-6, 0, 20), 3: (6, 0, 20)})
    form(f)
    f.fly(3)
    assert not f.behavior.forming and in_place(f) and f.closest >= 2, f.closest
    assert f.run.offsets == {2: (8, -8, 0), 3: (-8, -8, 0)}         # nobody was given another slot
    assert f.run.goals == {}


@pytest.mark.parametrize("spacing,apart", [(8.0, 6.0), (4.0, 3.0), (8.0, 2.5)])
@pytest.mark.parametrize("n", range(2, 11))
def test_forming_up_from_a_line_in_any_order(n, spacing, apart, monkeypatch):
    """The launch line may be tighter than the 3 m between slots: that can take a few freezes, never a near miss."""
    worst, most = math.inf, 0
    for k, shape in enumerate([*SHAPES] * 4):
        f = Flight(monkeypatch, n, shape, spacing, seed=100 * n + k, places=row(random.Random(100 * n + k), n, apart))
        freezes = persist(f)
        worst, most = min(worst, f.closest), max(most, freezes)
        assert worst >= HARD_MIN_M, (shape, k, worst)
        assert not f.behavior.forming and in_place(f), (shape, k)
        assert not freezes or apart < 6 or freezes == 1
    print(f"{n} drones, {spacing:g} m, {apart:g} m line: smallest {worst:.2f} m, at most {most} freezes")


def test_forming_up_while_the_leader_flies_and_turns(monkeypatch):
    for seed in range(12):
        f = Flight(monkeypatch, 5, "v", seed=seed, places=row(random.Random(seed), 5, 6))
        f.speed, f.turning = MOTION[seed % 4]
        form(f)
        assert f.closest >= HARD_MIN_M, (seed, f.closest)


def test_starting_too_close_backs_off_first(monkeypatch):
    f = Flight(monkeypatch, 3, "v", error=0.2, places={2: (6, 0, 20), 3: (7.5, 0, 20)})
    persist(f)
    assert in_place(f) and f.closest >= HARD_MIN_M, f.closest


def test_errors_are_measured_from_the_final_slot(monkeypatch):
    """Whatever waits for the formation (routes, missions) must not see the planned path as arrival."""
    f = Flight(monkeypatch, 3, "v", places={2: (-6, 0, 20), 3: (6, 0, 20)})
    f.fly(3)
    assert f.behavior.live(f.run)["join"]["state"] == "moving"
    assert all(d["error_m"] > 8 for d in f.run.status()["followers"])


def test_no_safe_path_holds_everyone(monkeypatch):
    f = Flight(monkeypatch, 3, "v", min_alt=19.5, places={2: (-6, 0, 20.2), 3: (6, 0, 20.2)}, error=0)
    monkeypatch.setattr("swarmctl.behaviors.formation.MAX_ALT", 20.8)
    assert "No safe path" in f.behavior.preview(f.run)["problems"][0]
    before = {i: list(f.copters[i].pos) for i in (2, 3)}
    f.fly(30)
    assert f.frozen and "No safe path" in f.behavior.change.reason
    assert all(math.dist(f.copters[i].pos, p) < 1 for i, p in before.items())
    assert not f.behavior.form_up(f.run)["started"]


def test_pilot_takeover_while_forming_up(monkeypatch):
    f = Flight(monkeypatch, 4, "v", places={2: (-6, 0, 20), 3: (6, 0, 20), 4: (12, 0, 20)})
    f.fly(6)
    f.copters[3].obeys = False
    f.vehicles[3].mode, f.vehicles[3].excluded = LOITER, "LOITER by pilot or failsafe"
    f.commanded.clear()
    f.run.drop(3, f.vehicles[3].excluded)
    assert f.frozen and "forming up stopped" in f.events[-1][1]
    f.fly(10)
    assert f.behavior.form_up(f.run)["started"]
    form(f)
    assert 3 not in f.commanded and f.closest >= HARD_MIN_M and not f.behavior.forming


def test_a_resumed_drone_does_not_dash_back(monkeypatch):
    f = Flight(monkeypatch, 3, "v")
    f.fly(2)
    f.copters[2].pos[:2] = [-14, -8]        # blown to the far side of drone 3 while paused
    f.behavior.on_resume(f.run, [2])
    assert f.behavior.forming
    persist(f)
    assert in_place(f) and f.closest >= HARD_MIN_M, f.closest


def test_preview_before_start(monkeypatch):
    f = Flight(monkeypatch, 3, "v", places={2: (-6, 0, 20), 3: (6, 0, 20)})
    for i in (2, 3):
        f.vehicles[i].mode = LOITER         # not taken into GUIDED until Start
    r = f.behavior.preview(f.run)
    assert not r["problems"] and r["by_height"] and r["gap"] >= 2 and len(r["paths"]) == 2
    assert not f.commanded


def test_already_in_place(monkeypatch):
    f = Flight(monkeypatch, 4, "v", places={})
    f.fly(15, lambda: not f.behavior.forming)
    assert not f.behavior.forming and in_place(f)


@pytest.mark.parametrize("joining", [True, False])
def test_followers_stay_up_when_the_leader_lands(joining, monkeypatch):
    f = Flight(monkeypatch, 4, "v", places={2: (-6, 0, 20), 3: (6, 0, 20), 4: (12, 0, 20)} if joining else None)
    f.fly(1)
    if not joining:
        assert f.change("line")["started"]
    f.fly(3)
    lead, lowest = f.copters[1], math.inf
    for _ in range(400):                # comes down at 1.5 m/s and stays on the ground
        lead.pos[2] = max(0.0, lead.pos[2] - 0.15)
        lead.vel[2] = -1.5 if lead.pos[2] else 0.0
        lead.obeys = False
        f.fly(0.1)
        lowest = min(lowest, *(f.copters[i].pos[2] for i in (2, 3, 4)))
    assert lowest > f.behavior.min_alt - 1, lowest
    assert f.closest >= HARD_MIN_M


def test_forming_up_around_a_leader_on_the_ground(monkeypatch):
    f = Flight(monkeypatch, 3, "v", places={2: (-6, 0, 10), 3: (6, 0, 10)})
    lead = f.copters[1]
    lead.pos[2], lead.obeys, f.vehicles[1].alt = 0.0, False, 0.0
    persist(f)
    f.fly(2)
    assert not f.behavior.forming and f.closest >= HARD_MIN_M
    assert all(f.copters[i].pos[2] > f.behavior.min_alt - 1 for i in (2, 3))
