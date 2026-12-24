"""Timing for drones whose survey lines cross: who is where, when, and who goes first.

A timed cross grid has one drone on the lines in one direction while another flies the lines at right
angles over the same ground, at the same time. Three things keep them apart:

  * plan(): every drone's whole flight is worked out in time (Track). The first drone flies at full speed.
    Each later one gets a corner to start from, a start offset and a speed for every line, chosen so that it
    passes each crossing well before or after the others. The speeds go into the uploaded mission.
  * regions(): the stretches of two flights that are close to each other, and which drone goes first there.
  * allowed_pace(): in flight, how fast a drone may go so that it never reaches such a stretch before the
    drone that goes first has left it. The live side is in crossgrid.py.

Metres in a flat local frame, seconds. No MAVLink, no asyncio.
"""
from __future__ import annotations

import heapq
import math
from dataclasses import dataclass, field

import numpy as np

ACCEL, CLIMB, DESCENT = 2.5, 2.5, 1.5     # ArduCopter's WPNAV_ACCEL, WPNAV_SPEED_UP and WPNAV_SPEED_DN defaults
CORNER = 1.5                              # m/s kept through a turn between two legs
LIVE_GAP = 8.0                            # m: in flight, no drone enters a crossing the other is within this of
LEVEL_GAP = 4.0                           # m: drones further apart than this in height don't count as close
SPEEDS = (1.0, 0.9, 0.8, 0.7, 0.6, 0.5, 0.4, 0.3)     # parts of the survey speed a line may be flown at
SLOWEST = 0.8                             # m/s: no line is planned slower than this
MAX_OFFSET = 90                           # s a drone may wait at its start
DT = 0.2                                  # s between samples of a flight
EVERY = 3                                 # samples between two checks while searching: 0.6 s


# --------------------------------------------------------------------------- one drone's flight in time
def leg_profile(d: float, climb: float, v: float) -> tuple[float, tuple]:
    """(seconds, shape) for a straight leg of d metres over the ground and `climb` metres up."""
    c = min(CORNER, v)
    ramp = (v * v - c * c) / (2 * ACCEL)
    top = v if 2 * ramp <= d else math.sqrt(ACCEL * d + c * c)
    t_ramp = (top - c) / ACCEL
    ramp = (top * top - c * c) / (2 * ACCEL)
    t = 2 * t_ramp + max(0.0, d - 2 * ramp) / top
    up = climb / CLIMB if climb > 0 else -climb / DESCENT
    return max(t, up, 1e-3), (d, c, top, t_ramp, ramp, t)


def _part(shape, dur: float, tau):
    """Part of the leg (0..1) flown after tau seconds."""
    d, c, top, t_ramp, ramp, t = shape
    if d < 0.01 or t < dur - 1e-9:                    # climbing takes longer: evenly
        return np.clip(tau / dur, 0, 1)
    tau = np.clip(tau, 0, t)
    left = t - tau
    s = np.where(tau < t_ramp, c * tau + ACCEL * tau * tau / 2,
                 np.where(left < t_ramp, d - (c * left + ACCEL * left * left / 2), ramp + top * (tau - t_ramp)))
    return np.clip(s / d, 0, 1)


@dataclass
class Leg:
    """A straight move, or a wait when a == b. `item` is the mission item flown to (1 = first)."""
    a: tuple
    b: tuple
    speed: float
    wait: float = 0.0
    item: int = 0

    def __post_init__(self):
        self.length = math.dist(self.a, self.b)
        if self.wait:
            self.dur, self.shape = self.wait, None
        else:
            self.dur, self.shape = leg_profile(math.dist(self.a[:2], self.b[:2]), self.b[2] - self.a[2], self.speed)

    def at(self, tau):
        a, b = np.array(self.a), np.array(self.b)
        if self.shape is None:
            return np.repeat(a[None], len(tau), 0)
        return a + (b - a) * _part(self.shape, self.dur, tau)[:, None]


@dataclass
class Track:
    """A drone's flight from where it waits to start, to above its landing spot. Time 0 is when it sets off."""
    legs: list[Leg]
    offset: float = 0.0                   # s after the first drone of the plan
    t0: list[float] = field(default_factory=list)      # start time and distance flown at the start of each leg
    s0: list[float] = field(default_factory=list)

    def __post_init__(self):
        t = s = 0.0
        self.t0, self.s0 = [], []
        for l in self.legs:
            self.t0.append(t)
            self.s0.append(s)
            t += l.dur
            s += l.length
        self.duration, self.length = t, s
        n = int(t / DT) + 2
        self.times = np.arange(n) * DT
        self.xyz = np.empty((n, 3))
        self.xyz[:] = self.legs[-1].b if self.legs else 0
        self.dist = np.full(n, s)
        for l, a, d in zip(self.legs, self.t0, self.s0):
            i, j = math.ceil(a / DT - 1e-9), math.floor((a + l.dur) / DT + 1e-9) + 1
            tau = self.times[i:j] - a
            self.xyz[i:j] = l.at(tau)
            self.dist[i:j] = d + (l.length * _part(l.shape, l.dur, tau) if l.shape else 0.0)
        self.dist = np.maximum.accumulate(np.minimum(self.dist, s))

    def s_at(self, t):
        return np.interp(t, self.times, self.dist)

    def t_at(self, s):
        return np.interp(s, self.dist, self.times)

    def pos_at(self, t):
        return np.stack([np.interp(t, self.times, self.xyz[:, k]) for k in range(3)], -1)

    def turning(self, t: float) -> bool:
        """Speeding up or slowing down for a turn, or climbing, around time t."""
        for l, a in zip(self.legs, self.t0):
            if a <= t < a + l.dur:
                ramp = l.shape[3] + 1.0 if l.shape else math.inf
                return l.a[2] != l.b[2] or t - a < ramp or a + l.dur - t < ramp
        return True

    def progress(self, item: int, p: tuple, last: float = 0.0) -> float:
        """Metres flown, for a drone at p flying to mission item `item`."""
        found = None
        for l, s in zip(self.legs, self.s0):
            if l.item == item and l.length > 0:
                ab = [q - r for q, r in zip(l.b, l.a)]
                f = sum((x - r) * q for x, r, q in zip(p, l.a, ab)) / l.length ** 2
                found = s + l.length * min(1.0, max(0.0, f))
            elif l.item == item and found is None:
                found = s
        if found is None:
            return self.length if self.legs and item > self.legs[-1].item else last
        return found


def _timeline(tracks, T: int):
    """Positions of every flight every DT from the start of the plan, waiting included. NaN once it is over."""
    out = np.full((len(tracks), T, 3), np.nan)
    for k, tr in enumerate(tracks):
        i = min(T, round(tr.offset / DT))
        out[k, :i] = tr.legs[0].a
        n = min(T - i, len(tr.xyz) - 1)
        if n > 0:
            out[k, i:i + n] = tr.xyz[:n]
    return out


def closest(tracks: dict[int, Track]) -> tuple[float, tuple | None, float]:
    """(metres, pair, seconds) of the nearest any two drones at about the same height are planned to come."""
    ids = list(tracks)
    if len(ids) < 2:
        return math.inf, None, 0.0
    T = max(int((t.offset + t.duration) / DT) + 2 for t in tracks.values())
    p, best = _timeline(list(tracks.values()), T), (math.inf, None, 0.0)
    for i in range(len(ids)):
        for j in range(i + 1, len(ids)):
            d = np.hypot(*(p[i, :, :2] - p[j, :, :2]).T)
            d = np.where(np.abs(p[i, :, 2] - p[j, :, 2]) < LEVEL_GAP, d, np.inf)
            d = np.where(np.isnan(d), np.inf, d)
            k = int(np.argmin(d))
            if d[k] < best[0]:
                best = (float(d[k]), (ids[i], ids[j]), k * DT)
    return best


# --------------------------------------------------------------------------- planning
@dataclass
class Choice:
    """One way a drone could fly its lines. blocks[k] is a list of ("to", (x, y, z)) and ("wait", seconds):
    one per survey line, with the turn before it, then one for the way home."""
    gate: tuple
    blocks: list
    lead_in: float = 0.0                  # s from home to the gate


@dataclass
class Timed:
    choice: int
    offset: float
    speeds: list[float]                   # m/s, one per block
    track: Track


def _legs(start, block, v: float) -> tuple[list[Leg], tuple]:
    out, cur = [], start
    for what, x in block:
        if what == "wait":
            out.append(Leg(cur, cur, v, wait=x))
        elif math.dist(cur, x) > 0.01:
            out.append(Leg(cur, x, v))
            cur = x
    return out, cur


def _speeds(speed: float) -> list[float]:
    return [round(f * speed, 2) for f in SPEEDS if f == 1.0 or f * speed >= SLOWEST]


def _fit(ch: Choice, speed: float, busy, gap: float, limit: float, budget: int = 20000):
    """The quickest way to fly one choice without coming within `gap` of the drones already planned
    (busy: their positions over time). Searches over a start offset and a speed for each block."""
    options, paths, cur = [], {}, ch.gate
    for block in ch.blocks:
        opts, end = [], cur
        for v in _speeds(speed):
            legs, end = _legs(cur, block, v)
            opts.append((v, sum(l.dur for l in legs), legs))
        options.append(opts)
        cur = end
    rest = [0.0]                          # quickest time from the start of each block to the end
    for opts in reversed(options):
        rest.append(rest[-1] + min(d for _, d, _ in opts))
    rest = rest[::-1]
    T = busy.shape[1]

    def clash(t, b, k):
        if not len(busy) or not options[b][k][2]:
            return False
        xyz = paths.get((b, k))
        if xyz is None:
            xyz = paths[b, k] = Track(options[b][k][2]).xyz[::EVERY]
        k = np.rint((t + np.arange(len(xyz)) * EVERY * DT) / DT).astype(int)
        n = int(np.searchsorted(k, T))
        d = busy[:, k[:n]] - xyz[None, :n]
        return bool(((d[..., 0] ** 2 + d[..., 1] ** 2 < gap * gap) & (np.abs(d[..., 2]) < LEVEL_GAP)).any())

    # how long it can wait at its start before somebody comes past
    free = MAX_OFFSET
    if len(busy):
        d = busy - np.array(ch.gate)
        near = ((d[..., 0] ** 2 + d[..., 1] ** 2 < gap * gap) & (np.abs(d[..., 2]) < LEVEL_GAP)).any(0)
        if near.any():
            free = min(free, int(np.argmax(near)) * DT)
    # Cheapest first. An entry says "fly block b from time t at its k-th speed"; the next slower speed is only
    # looked at once this one has come up, so a plan with few conflicts is found almost at once.
    q, seen, n = [], set(), 0

    def add(b, k, t, off, vs):
        nonlocal n
        n += 1
        heapq.heappush(q, (t + options[b][k][1] + rest[b + 1], n, b, k, t, off, vs))
    for off in range(0, int(free) + 1) if len(busy) else [0]:
        add(0, 0, float(off), float(off), ())
    while q and budget:
        cost, _, b, k, t, off, vs = heapq.heappop(q)
        if cost + ch.lead_in >= limit:
            return None
        if k + 1 < len(options[b]):
            add(b, k + 1, t, off, vs)
        v, dur, _ = options[b][k]
        budget -= 1
        end = t + dur
        if (b, round(end * 2)) in seen or clash(t, b, k):
            continue
        seen.add((b, round(end * 2)))
        if b + 1 == len(options):
            return end, off, [*vs, v]
        add(b + 1, 0, end, off, (*vs, v))
    return None


def build_track(ch: Choice, speeds: list[float], offset: float = 0.0) -> Track:
    legs, cur = [], ch.gate
    for block, v in zip(ch.blocks, speeds):
        part, cur = _legs(cur, block, v)
        legs += part
    return Track(legs, offset)


def stopping(speed: float) -> float:
    """Metres a drone needs to stop: half a second to hear of it, the braking, and a metre to spare."""
    return 1.0 + speed / 2 + speed * speed / (2 * ACCEL)


def gaps(speed: float) -> list[float]:
    """Distances to plan for, best first. With the first, a drone at full speed can still stop LIVE_GAP short of
    one that suddenly stands still in a crossing. (Two drones at right angles, one d metres of flight behind the
    other, come within d / sqrt(2) of each other.)"""
    best = (2 * LIVE_GAP + stopping(speed) + 1.0) / math.sqrt(2)
    return [best, (best + 10.0) / 2, 10.0]


def plan(choices: dict[int, list[Choice]], speed: float) -> tuple[dict[int, Timed], float] | None:
    """Time every drone. Returns ({drone: Timed}, distance planned for), or None if no timing keeps them apart."""
    def line(c):
        n = max(1, len(c.blocks) - 1)
        return sum(b.length for b in build_track(c, [speed] * len(c.blocks)).legs) / n
    order = sorted(choices, key=lambda s: -line(choices[s][0]))        # long lines set the beat, short ones fit in
    for gap in gaps(speed):
        done: dict[int, Timed] = {}
        for s in order:
            T = max([int((d.track.offset + d.track.duration) / DT) + 2 for d in done.values()], default=1)
            busy = _timeline([d.track for d in done.values()], T) if done else np.empty((0, 1, 3))
            best, limit = None, math.inf
            for k, ch in enumerate(choices[s]):
                got = _fit(ch, speed, busy, gap, limit)
                if got:
                    limit, best = got[0] + ch.lead_in, (k, got)
            if best is None:
                break
            k, (_, off, vs) = best
            done[s] = Timed(k, off, vs, build_track(choices[s][k], vs, off))
        else:
            first = min(d.offset for d in done.values())
            for d in done.values():
                d.offset -= first
                d.track.offset -= first
            return done, gap
    return None


# --------------------------------------------------------------------------- who goes first
@dataclass
class Region:
    """Where two flights are within LIVE_GAP of each other: metres s0..s1 of the first drone's flight and
    u0..u1 of the second's. `limit` says how far the second may be, for each metre of the first; `back` the
    reverse, for when the second is already in there."""
    first: int
    second: int
    s0: float
    s1: float
    u0: float
    u1: float
    limit: np.ndarray
    back: np.ndarray

    def flipped(self):
        return Region(self.second, self.first, self.u0, self.u1, self.s0, self.s1, self.back, self.limit)


def _points(leg: Leg, s0: float):
    n = max(1, math.ceil(leg.length))
    f = np.linspace(0, 1, n + 1)
    a, b = np.array(leg.a), np.array(leg.b)
    return s0 + f * leg.length, a + (b - a) * f[:, None]


def regions(tracks: dict[int, Track], gap: float = LIVE_GAP) -> list[Region]:
    out, ids = [], list(tracks)
    pts = {s: [_points(l, d) for l, d in zip(tracks[s].legs, tracks[s].s0) if l.length > 0.01] for s in ids}
    pad = np.array([gap, gap, LEVEL_GAP])
    boxes = {s: [(p.min(0) - pad, p.max(0) + pad) for _, p in pts[s]] for s in ids}
    for i, a in enumerate(ids):
        for b in ids[i + 1:]:
            if not pts[a] or not pts[b]:
                continue
            lo, hi = np.array([p.min(0) for _, p in pts[b]]), np.array([p.max(0) for _, p in pts[b]])
            for (sa, pa), (alo, ahi) in zip(pts[a], boxes[a]):
                for k in np.nonzero((lo <= ahi).all(1) & (hi >= alo).all(1))[0]:
                    sb, pb = pts[b][k]
                    d = pa[:, None] - pb[None]
                    near = (d[..., 0] ** 2 + d[..., 1] ** 2 < gap * gap) & (np.abs(d[..., 2]) < LEVEL_GAP)
                    if not near.any():
                        continue
                    ia, ib = np.nonzero(near.any(1))[0], np.nonzero(near.any(0))[0]
                    ia, ib = slice(ia[0], ia[-1] + 1), slice(ib[0], ib[-1] + 1)
                    near, sa_, sb_ = near[ia, ib], sa[ia], sb[ib]
                    lim_b = np.where(near, sb_[None], np.inf).min(1)       # lowest point of b that is close, per metre of a
                    lim_a = np.where(near, sa_[:, None], np.inf).min(0)
                    lim_b = np.minimum.accumulate(lim_b[::-1])[::-1]
                    lim_a = np.minimum.accumulate(lim_a[::-1])[::-1]
                    r = Region(a, b, sa_[0], sa_[-1], sb_[0], sb_[-1], lim_b, lim_a)
                    ta = tracks[a].offset + float(tracks[a].t_at((r.s0 + r.s1) / 2))
                    tb = tracks[b].offset + float(tracks[b].t_at((r.u0 + r.u1) / 2))
                    out.append(r if ta <= tb else r.flipped())
    return out


# --------------------------------------------------------------------------- in flight
HORIZON = np.arange(0.0, 30.5, 0.5)       # s looked ahead
PACES = (1.0, 0.9, 0.8, 0.7, 0.6, 0.5, 0.4, 0.3, 0.2, 0.0)


@dataclass
class Now:
    """Where one drone is on its flight. pace: 1 = as planned, 0 = standing still. As it really flies, so a drone
    held up by the wind is seen to be late before it is."""
    s: float
    t: float
    pace: float = 1.0
    lost: bool = False


def _limit(r: Region, s):
    n = len(r.limit)
    k = np.clip(np.floor((s - r.s0) / max(r.s1 - r.s0, 1e-6) * (n - 1)), 0, n - 1).astype(int)
    return np.where(s < r.s0, r.limit[0], np.where(s > r.s1, np.inf, r.limit[k]))


def in_force(r: Region, now: dict[int, Now], tracks: dict[int, Track]) -> Region | None:
    """The region as it applies now: None once either drone is past it, turned round when the second drone is
    already inside (it was moved, or its link was lost) and the first is not."""
    x, y = now.get(r.first), now.get(r.second)
    if x is None or y is None or x.s > r.s1 or y.s > r.u1:
        return None
    if x.s < r.s0:
        if y.s > r.u0:
            return r.flipped()
        if y.lost and not x.lost:         # it can't be told to wait: go first only if there is time
            clear = (float(tracks[r.first].t_at(r.s1)) - x.t) / max(x.pace, 0.05)
            if clear + 2 > (float(tracks[r.second].t_at(r.u0)) - y.t) / 1.1:
                return r.flipped()
    return r


def allowed_pace(me: int, now: dict[int, Now], tracks: dict[int, Track], regs: list[Region]) -> tuple[float, int | None]:
    """(part of the planned speed drone `me` may fly at, the drone it is waiting for)."""
    mine, tr = now[me], tracks[me]
    speed = max(l.speed for l in tr.legs)
    active = []
    for r in regs:
        if me not in (r.first, r.second):
            continue
        q = in_force(r, now, tracks)
        if q and q.second == me and q.u0 - stopping(speed) <= tr.s_at(mine.t + HORIZON[-1]):
            x = now[q.first]
            rate = x.pace * (0.85 if x.lost else 1.0)
            active.append((q.first, _limit(q, tracks[q.first].s_at(x.t + rate * HORIZON))))
    if not active:
        return 1.0, None
    blocker = None
    for pace in PACES:
        ahead = np.maximum(tr.s_at(mine.t + pace * HORIZON), mine.s) + (stopping(pace * speed) if pace else 0.0)
        bad = next((x for x, lim in active if (ahead >= lim).any()), None)
        if bad is None:
            return pace, blocker
        blocker = bad
        if pace == 0:
            return 0.0, blocker
    return 0.0, blocker
