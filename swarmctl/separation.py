"""Keeps drones apart while a group changes shape. Pure geometry: no UI, no MAVLink.

    p = plan(starts, slots, others, speed=2)     # who goes where and how, or raises Refused
    move = Transition(p, catch_up=3)
    move.step(dt, leader, followers, others, heading)   # every tick: what to command, relative to the leader

Positions are (x, y, z) metres. A plan lives in the leader's frame (right, forward, up), so it stays
valid while the leader flies and turns. Transition works in (east, north, up) from any shared origin.

Heights. Two drones' height difference is known in two ways: from each one's height above its own home,
and from its altitude above sea level. The first is wrong if they launched from different levels, the
second drifts with GPS. `bias` is the disagreement (home level relative to the leader's), and every
distance here is the smallest one between the two readings.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field

HARD_MIN_M = 1.0        # nothing may be configured below this
PLAN_GAP_M = 2.0        # paths are planned, and frozen in flight, at this distance
COMFORT_M = 1.0         # extra room preferred when planning, for position error
LOOKAHEAD_S = 2.0
NEARBY_M = 15.0         # an outside drone with an unknown position matters if it was last seen this close
CLIMB, DESCEND = 1.5, 1.0       # m/s, inside ArduCopter's default limits
RESPONSE_S = 1.0        # a drone does what it is told about this much later
BRAKE_S = 2.0
MAX_LATENCY_S = 0.5
STEADY_MPS = 1.2        # a plan starts from rest, so drones moving faster than this within the group stop first
SWING_DEG = 12.0        # ...as they do while the group swings round faster than this, degrees a second
RAMP_S = 2.0            # speeding up and slowing down, so drones can track the path

Vec = tuple[float, float, float]


@dataclass(frozen=True)
class Drone:
    id: int
    pos: Vec
    vel: Vec = (0.0, 0.0, 0.0)
    bias: float = 0.0
    problem: str = ""       # why its position can't be trusted or it can't be commanded


@dataclass(frozen=True)
class Conflict:
    a: int
    b: int
    gap: float


class Refused(Exception):
    """No safe path. `conflicts` holds the pairs in the way, closest first."""

    def __init__(self, conflicts: list[Conflict]):
        self.conflicts = conflicts
        super().__init__("; ".join(f"#{c.a} and #{c.b} would pass {c.gap:.1f} m apart" for c in conflicts))


def safe_gap(metres: float) -> float:
    """A separation setting, never below the hard minimum."""
    return max(HARD_MIN_M, metres) if math.isfinite(metres) else PLAN_GAP_M


def _add(a, b, k=1.0):
    return a[0] + b[0] * k, a[1] + b[1] * k, a[2] + b[2] * k


def _sub(a, b):
    return a[0] - b[0], a[1] - b[1], a[2] - b[2]


def turn(v: Vec, heading_deg: float) -> Vec:
    """(right, forward, up) for a leader facing heading_deg -> (east, north, up). Negative undoes it."""
    c, s = math.cos(math.radians(heading_deg)), math.sin(math.radians(heading_deg))
    return v[0] * c + v[1] * s, v[1] * c - v[0] * s, v[2]


# ---------------------------------------------------------------- closest approach
def _low(p, v, t0, t1):
    vv = v[0] * v[0] + v[1] * v[1] + v[2] * v[2]
    t = t0 if vv < 1e-12 else min(t1, max(t0, -(p[0] * v[0] + p[1] * v[1] + p[2] * v[2]) / vv))
    return math.hypot(p[0] + v[0] * t, p[1] + v[1] * t, p[2] + v[2] * t)


def closest_approach(p: Vec, v: Vec, duration: float, bias: float = 0.0) -> float:
    """Smallest distance over `duration` between two drones p apart, moving at v relative to each other.
    The true height difference is taken to be anywhere from p[2] to p[2] + bias."""
    if abs(bias) < 1e-3:
        return _low(p, v, 0.0, duration)
    lo, hi = min(0.0, bias), max(0.0, bias)
    cuts = [0.0, duration]
    if abs(v[2]) > 1e-9:
        cuts += [t for t in (-(p[2] + lo) / v[2], -(p[2] + hi) / v[2]) if 0 < t < duration]
    cuts.sort()
    best = math.inf
    for t0, t1 in zip(cuts, cuts[1:]):
        z = p[2] + v[2] * (t0 + t1) / 2
        if z + lo > 0:
            q, w = (p[0], p[1], p[2] + lo), v
        elif z + hi < 0:
            q, w = (p[0], p[1], p[2] + hi), v
        else:                                   # the two readings straddle zero: could be level
            q, w = (p[0], p[1], 0.0), (v[0], v[1], 0.0)
        best = min(best, _low(q, w, t0, t1))
    return best


# ---------------------------------------------------------------- who goes where
def assign(starts: list[Vec], slots: list[Vec]) -> list[int]:
    """Slot index for each start, with the lowest total squared distance (Hungarian method)."""
    n = len(starts)
    if len(slots) != n:
        raise ValueError("Each drone needs exactly one slot")
    cost = [[sum((a - b) ** 2 for a, b in zip(p, q)) for q in slots] for p in starts]
    u, v, match, way = [0.0] * (n + 1), [0.0] * (n + 1), [0] * (n + 1), [0] * (n + 1)
    for i in range(1, n + 1):
        match[0], j0 = i, 0
        least, used = [math.inf] * (n + 1), [False] * (n + 1)
        while match[j0]:
            used[j0] = True
            row, delta, j1 = match[j0], math.inf, 0
            for j in range(1, n + 1):
                if used[j]:
                    continue
                c = cost[row - 1][j - 1] - u[row] - v[j]
                if c < least[j]:
                    least[j], way[j] = c, j0
                if least[j] < delta:
                    delta, j1 = least[j], j
            for j in range(n + 1):
                if used[j]:
                    u[match[j]] += delta
                    v[j] -= delta
                else:
                    least[j] -= delta
            j0 = j1
        while j0:
            match[j0], j0 = match[way[j0]], way[j0]
    out = [0] * n
    for j in range(1, n + 1):
        out[match[j] - 1] = j - 1
    return out


# ---------------------------------------------------------------- paths
class Leg:
    """Everyone flies a straight line, starting and finishing together."""

    def __init__(self, start: dict[int, Vec], end: dict[int, Vec], speed: float):
        self.start = start
        self.move = {i: _sub(end[i], start[i]) for i in start}
        cruise = max((max(math.hypot(*m) / speed, m[2] / CLIMB, -m[2] / DESCEND) for m in self.move.values()),
                     default=0.0)
        self.ramp = min(RAMP_S, math.sqrt(cruise * RAMP_S))
        self.cruise = max(cruise, 1e-9)
        self.duration = 2 * self.ramp if cruise < RAMP_S else cruise + RAMP_S

    def progress(self, t: float) -> tuple[float, float]:
        """Share of the way done and its rate at time t."""
        if t <= 0:
            return 0.0, 0.0
        if t >= self.duration:
            return 1.0, 0.0
        k = 1 / (self.cruise * RAMP_S)
        if t < self.ramp:
            return k * t * t / 2, k * t
        left = self.duration - t
        if left < self.ramp:
            return 1 - k * left * left / 2, k * left
        return k * self.ramp * (t - self.ramp / 2), k * self.ramp

    def times(self) -> list[float]:
        r = [self.ramp * i / 4 for i in range(5)]
        return sorted(set(r + [self.duration - x for x in r])) if self.duration > 1e-6 else [0.0, 0.0]


@dataclass
class Plan:
    legs: list[Leg]
    end: dict[int, Vec]             # where each drone finishes
    slots: dict[int, int]           # which slot it was given
    gap: float = math.inf           # smallest distance planned
    by_height: bool = False
    duration: float = field(init=False)

    def __post_init__(self):
        self.duration = sum(leg.duration for leg in self.legs)

    def at(self, t: float) -> dict[int, tuple[Vec, Vec]]:
        """Position and velocity of every drone, relative to the leader, at time t."""
        for leg in self.legs:
            if t < leg.duration or leg is self.legs[-1]:
                s, rate = leg.progress(t)
                return {i: (_add(leg.start[i], m, s), (m[0] * rate, m[1] * rate, m[2] * rate))
                        for i, m in leg.move.items()}
            t -= leg.duration


def _conflicts(p: Plan, starts: list[Drone], others: list[Drone], need: float) -> list[Conflict]:
    """Closest approach of every pair over the whole plan. Sets p.gap; returns pairs closer than `need`.
    A pair that starts closer than that is allowed only if it never gets closer still."""
    bias = {d.id: d.bias for d in starts}
    ids = [d.id for d in starts]
    pairs = [(a, b) for i, a in enumerate(ids) for b in ids[i + 1:]]
    low: dict[tuple[int, int], float] = {}
    t0 = 0.0
    for leg in p.legs:
        times = leg.times()
        for a, b in zip(times, times[1:]):
            sa, sb = leg.progress(a)[0], leg.progress(b)[0]
            here = {i: _add(leg.start[i], m, sa) for i, m in leg.move.items()}
            step = {i: tuple(x * (sb - sa) for x in m) for i, m in leg.move.items()}
            for i, j in pairs:
                g = closest_approach(_sub(here[j], here[i]), _sub(step[j], step[i]), 1.0, bias[j] - bias[i])
                low[i, j] = min(low.get((i, j), math.inf), g)
            for o in others:
                at = _add(o.pos, o.vel, t0 + a)
                go = tuple(x * (b - a) for x in o.vel)
                for i in ids:
                    g = closest_approach(_sub(at, here[i]), _sub(go, step[i]), 1.0, o.bias - bias[i])
                    low[i, o.id] = min(low.get((i, o.id), math.inf), g)
        t0 += leg.duration
    everyone = {d.id: d for d in [*starts, *others]}
    p.gap = min(low.values(), default=math.inf)
    out = []
    for (i, j), g in low.items():
        if g >= need:
            continue
        a, b = everyone[i], everyone[j]
        first = closest_approach(_sub(b.pos, a.pos), (0.0, 0.0, 0.0), 0.0, b.bias - a.bias)
        if g < max(HARD_MIN_M, min(need, first - 0.02)):
            out.append(Conflict(i, j, g))
    return sorted(out, key=lambda c: c.gap)


def _layers(order, edges, starts, end, others, need, floor, ceiling, down) -> dict[int, float] | None:
    """A height for each drone to cross at, so that every pair in `edges` is `need` apart vertically."""
    known = {o.id: (o.pos[2], o.bias) for o in others}
    out: dict[int, float] = {}
    for d in order:
        near = []
        for e in edges:
            if d.id in e:
                j = e[0] if e[1] == d.id else e[1]
                if j in known:
                    z, bias = known[j]
                    near.append((z, need + abs(bias - d.bias)))
        z0, z1 = starts[d.id].pos[2], end[d.id][2]
        options = [z0, z1] + [z + k * step for z, step in near for k in ((-1, 1) if down else (1,))]
        options = [z for z in options if floor <= z <= ceiling
                   and all(abs(z - other) >= step - 1e-6 for other, step in near)]
        if not options:
            return None
        out[d.id] = min(options, key=lambda z: abs(z - z0) + abs(z - z1))
        known[d.id] = (out[d.id], d.bias)
    return out


def _over_and_under(edges, starts, end, slots, others, need, speed, floor, ceiling):
    """Separate by height, reshape, then go to the final heights. Yields each plan tried."""
    by_id = {d.id: d for d in starts}
    here = {d.id: d.pos for d in starts}
    orders = [sorted(starts, key=lambda d: -sum(d.id in e for e in edges)), starts, starts[::-1]]
    for order in orders:
        for down in (True, False):
            found = set(edges)
            for _ in range(len(starts) + 3):
                z = _layers(order, found, by_id, end, others, need, floor, ceiling, down)
                if z is None:
                    break
                up = {i: (p[0], p[1], z[i]) for i, p in here.items()}
                over = {i: (p[0], p[1], z[i]) for i, p in end.items()}
                p = Plan([Leg(here, up, speed), Leg(up, over, speed), Leg(over, end, speed)], end, slots,
                         by_height=True)
                bad = _conflicts(p, starts, others, need)
                yield p, bad
                new = {(c.a, c.b) for c in bad} - found
                if not new:
                    break
                found |= new


def plan(starts: list[Drone], slots: list[Vec], others: list[Drone], *, speed: float, gap: float = PLAN_GAP_M,
         heights: dict[int, float] | None = None, floor: float = -math.inf, ceiling: float = math.inf,
         keep: bool = False) -> Plan:
    """Paths from where the drones really are to `slots`, all in the leader's frame.

    `others` are the leader, at (0, 0, 0), and any drone outside the group, with its velocity relative to
    the leader. `heights` lets each drone keep its own height whichever slot it gets. Heights stay between
    `floor` and `ceiling`. With `keep`, each drone goes to the slot listed for it, in the order of `starts`,
    even if that makes paths cross. Raises Refused, naming the drones in conflict, when no safe path is found.
    """
    gap = safe_gap(gap)
    flat = [d.pos if heights is None else (d.pos[0], d.pos[1], 0.0) for d in starts]
    goal = slots if heights is None else [(s[0], s[1], 0.0) for s in slots]
    chosen = {d.id: k for d, k in zip(starts, range(len(starts)) if keep else assign(flat, goal))}
    end = {i: slots[k] if heights is None else (slots[k][0], slots[k][1], heights[i]) for i, k in chosen.items()}
    direct = Plan([Leg({d.id: d.pos for d in starts}, end, speed)], end, chosen)
    tried = []
    for need in (gap + COMFORT_M, gap + COMFORT_M / 2, gap):
        bad = _conflicts(direct, starts, others, need)
        if not bad:
            return direct
        tried.append(bad)
        for p, left in _over_and_under([(c.a, c.b) for c in bad], starts, end, chosen, others, need, speed,
                                       floor, ceiling):
            if not left:
                return p
            tried.append(left)
    # tell the operator about the attempt that came nearest to working
    raise Refused(max(tried, key=lambda bad: bad[0].gap))


# ---------------------------------------------------------------- in flight
class Transition:
    """Flies a Plan and freezes it if anything looks wrong. A frozen change never restarts by itself:
    followers keep their places around the leader until a new plan is made from where they are."""

    def __init__(self, p: Plan, *, catch_up: float, heading: float = 0.0, gap: float = PLAN_GAP_M,
                 gain: float = 0.5, latency: float = 0.0):
        self.plan, self.heading = p, heading
        self.catch_up, self.gain = catch_up, max(gain, 0.3)
        self.gap = safe_gap(gap)
        self.t = self.clock = 0.0
        self.state = "moving"               # settling, moving, frozen or done
        self.reason = ""
        self.min_gap = math.inf             # smallest live distance seen
        # Radio delay makes every follower trail a moving leader by about its speed times `latency` seconds.
        # Aiming that much further along the leader's way keeps the drones where they were planned.
        self.latency = min(MAX_LATENCY_S, max(0.0, latency))
        self._swing = 0.0                   # how fast the group is being turned, degrees a second
        self._rate = 1.0                    # < 1 while a drone is behind: everyone slows down together
        self._holding = 0.0                 # seconds since the hold began
        self._held: dict[int, Vec] = {}     # frozen: place relative to the leader, north-fixed

    @classmethod
    def settle(cls, ids, **kw) -> "Transition":
        """Hold everyone where they are, until they are steady enough for a plan from their positions."""
        still = {i: (0.0, 0.0, 0.0) for i in ids}
        t = cls(Plan([Leg(still, still, 1.0)], still, {}), **kw)
        t.state = "settling"
        return t

    @property
    def progress(self) -> float:
        return min(1.0, self.t / self.plan.duration) if self.plan.duration > 0 else float(self.arrived)

    def freeze(self, reason: str):
        if self.state != "frozen":
            if self.state != "settling":
                self._held, self._holding = {}, 0.0
            self.state, self.reason = "frozen", reason

    @property
    def arrived(self) -> bool:
        """The new shape is reached. The move may go on a little, to catch up with the leader's turn."""
        return self.state in ("moving", "done") and self.t >= self.plan.duration

    def _planned(self, ahead=0.0):
        """{id: (place, velocity)} commanded `ahead` seconds from now, relative to the leader."""
        heading, w = self.heading + self._swing * ahead, math.radians(self._swing)
        out = {}
        for i, (p, v) in self.plan.at(self.t + ahead * self._rate).items():
            p, v = turn(p, heading), turn(v, heading)
            out[i] = p, (v[0] * self._rate + w * p[1], v[1] * self._rate - w * p[0], v[2] * self._rate)
        return out

    def conflict(self, leader: Drone, followers: dict[int, Drone], others: list[Drone]) -> Conflict | None:
        """The pair heading closest together in the next LOOKAHEAD_S, if any is heading below the gap.
        Each drone is taken to keep its present velocity, plus the changes of velocity that are planned,
        which it makes RESPONSE_S late."""
        steps = 4
        dt = LOOKAHEAD_S / steps
        path = [self._planned(k * dt - RESPONSE_S) for k in range(steps + 1)]
        v0 = {i: v for i, (_, v) in path[0].items()}

        def moved(d, k):
            m = tuple(x * k * dt for x in d.vel)
            if d.id in followers and d.id in v0:
                extra = _sub(path[k][d.id][0], path[0][d.id][0])
                m = _add(_add(m, extra), v0[d.id], -k * dt)
            return m

        group = list(followers.values())
        track = {d.id: [_add(d.pos, moved(d, k)) for k in range(steps + 1)] for d in [leader, *group, *others]}
        worst = None
        for n, a in enumerate(group):
            for b in [*group[n + 1:], leader, *others]:
                bias = b.bias - a.bias
                now = closest_approach(_sub(b.pos, a.pos), (0.0, 0.0, 0.0), 0.0, bias)
                self.min_gap = min(self.min_gap, now)
                ta, tb = track[a.id], track[b.id]
                g = min(closest_approach(_sub(tb[k], ta[k]), _sub(_sub(tb[k + 1], tb[k]), _sub(ta[k + 1], ta[k])),
                                         1.0, bias) for k in range(steps))
                # already closer than the gap: a problem only if it is still closing
                if g < min(self.gap, now - 0.1) and (worst is None or g < worst.gap):
                    worst = Conflict(a.id, b.id, g)
        return worst

    def _trouble(self, leader, followers, others) -> str:
        for i in self.plan.end:
            d = followers.get(i)
            if d is None or d.problem:
                return f"#{i} {d.problem if d else 'left the formation'}"
        if leader.problem:
            return f"Leader #{leader.id} {leader.problem}"
        for o in others:
            if o.problem and any(math.dist(o.pos, d.pos) < NEARBY_M for d in [leader, *followers.values()]):
                return f"#{o.id} nearby {o.problem}"
        c = self.conflict(leader, followers, others)
        return f"#{c.a} and #{c.b} heading below {self.gap:g} m" if c else ""

    def step(self, dt: float, leader: Drone, followers: dict[int, Drone], others: list[Drone],
             heading: float) -> dict[int, tuple[Vec, Vec]]:
        """Advance by dt. Returns {id: (place, velocity)} relative to the leader (east, north, up) for the
        followers that may be commanded. `followers` leaves out any that may not be."""
        if self.state == "moving" and (why := self._trouble(leader, followers, others)):
            self.freeze(why)
        if self.state != "moving":
            self.clock += dt
            if self.state == "settling" and self.clock > 20:
                self.freeze("Followers can't settle")
            return self._hold(leader, followers, others, dt)
        if not self.arrived:
            self.clock += dt
            if self.clock > 3 * self.plan.duration + 30:
                self.freeze("Followers can't keep up")
                return self._hold(leader, followers, others, dt)
        now = self._planned()
        behind = max(math.dist(_sub(followers[i].pos, leader.pos), now[i][0]) for i in now)
        self._rate = min(1.0, max(0.0, (4.0 - behind) / 2.0))
        self.t = min(self.plan.duration, self.t + dt * self._rate)
        # Turn the whole group no faster than its outermost drone can follow, so it stays rigid.
        reach = max(1.0, *(math.hypot(p[0], p[1]) for p, _ in now.values()))
        limit = math.degrees((0.8 if self.arrived else 0.4) * self.catch_up / reach)
        error = (heading - self.heading + 180) % 360 - 180
        self._swing = max(-limit, min(limit, error / dt)) if dt > 0 else 0.0
        self.heading += self._swing * dt
        if self.arrived and abs(error) < 3 and behind < 3:
            self.state = "done"
        return self._aim(leader, {i: (*o, _sub(followers[i].pos, leader.pos)) for i, o in self._planned().items()})

    def _aim(self, leader, orders) -> dict[int, tuple[Vec, Vec]]:
        """(place, velocity, actual place) by drone -> what to command: the place, and the velocity with a
        pull towards the place. The two velocities together never exceed the catch-up speed."""
        out = {}
        for i, (place, vel, actual) in orders.items():
            place = _add(place, leader.vel, self.latency)
            out[i] = place, _capped(_add(vel, _sub(place, actual), self.gain), self.catch_up)
        return out

    def _hold(self, leader, followers, others, dt):
        """Keep station around the leader, and never fly towards a drone that is too close."""
        orders = {}
        self._holding += dt
        for i, d in followers.items():
            if i not in self.plan.end or d.problem:
                self._held.pop(i, None)         # wherever it is when it comes back becomes its place
                continue
            actual = _sub(d.pos, leader.pos)
            if self._holding < BRAKE_S and not steady(d, leader):   # keep the place where it stops
                self._held[i] = actual
            orders[i] = self._held.setdefault(i, actual), (0.0, 0.0, 0.0), actual
        out = self._aim(leader, orders)
        everyone = [leader, *followers.values(), *others]
        room = self.gap + COMFORT_M / 2         # a little more than the gap, so the next plan can start
        for i, (_, vel) in out.items():
            wanted = _add(leader.vel, vel)
            clear = stop_closing(followers[i], wanted, everyone, room)
            if clear != wanted:                 # don't let the position target pull it in either
                self._held[i] = orders[i][2]
                out[i] = _add(orders[i][2], leader.vel, self.latency), _sub(clear, leader.vel)
        return out


def steady(d: Drone, leader: Drone) -> bool:
    return math.dist(d.vel, leader.vel) < STEADY_MPS


def settled(leader: Drone, followers: list[Drone]) -> bool:
    """Is everyone flying along with the leader, or turning with it as one group no faster than SWING_DEG?"""
    at = [(_sub(d.pos, leader.pos), _sub(d.vel, leader.vel)) for d in followers]
    size = sum(p[0] ** 2 + p[1] ** 2 for p, _ in at)
    w = sum(p[1] * v[0] - p[0] * v[1] for p, v in at) / size if size > 1 else 0.0      # best fit, clockwise
    return abs(math.degrees(w)) < SWING_DEG and all(
        math.hypot(v[0] - w * p[1], v[1] + w * p[0], v[2]) < STEADY_MPS for p, v in at)


def _capped(v: Vec, limit: float) -> Vec:
    size = math.hypot(*v)
    return tuple(v) if size <= limit else tuple(x * limit / size for x in v)


def stop_closing(d: Drone, vel: Vec, others: list[Drone], gap: float = PLAN_GAP_M) -> Vec:
    """`vel` without the part that takes d towards any drone it would come within `gap` of. If they are
    already closer than that, or about to be, it backs away instead: a turning leader would otherwise
    drift into d."""
    gap = safe_gap(gap)
    for _ in range(2):          # twice: avoiding one drone may turn it towards another
        for o in others:
            if o.id == d.id:
                continue
            away = _sub(o.pos, d.pos)
            size = math.hypot(*away)
            bias = o.bias - d.bias
            # what they are really doing counts too: a drone answers its orders RESPONSE_S late
            soon = closest_approach(away, _sub(o.vel, d.vel), RESPONSE_S, bias)
            if size < 1e-6 or min(soon, closest_approach(away, _sub(o.vel, vel), LOOKAHEAD_S, bias)) >= gap:
                continue
            n = tuple(x / size for x in away)
            closing = sum((a - b) * k for a, b, k in zip(vel, o.vel, n))
            allowed = min(0.0, soon - gap)
            if closing > allowed:
                vel = _add(vel, n, allowed - closing)
    return vel
