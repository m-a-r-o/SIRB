"""Flies a timed cross grid: starts the drones together and keeps them in step.

Each drone's mission already holds a speed for every line, worked out by timing.py so that no two drones reach
a crossing together. Wind, turns and late starts still push real flights off that plan, so this:

  * holds every drone above its first line until all are there, then sends each one off at its planned moment;
  * several times a second, slows a drone down in good time if the one that goes first at the next crossing is
    late (DO_CHANGE_SPEED), and stops it in place if it must wait (DO_PAUSE_CONTINUE). It stays in AUTO, and a
    drone is never told to fly faster than planned, so photos keep their overlap;
  * stops a drone whose way is blocked by one that left the plan (pilot, failsafe) or was dragged off its line.

If a drone's link is lost, SIRB assumes it carries on as planned and makes the others keep clear of where it
should be. If the laptop itself is gone, the drones carry on with the timing in their missions.
"""
from __future__ import annotations

import asyncio
import math
import time
from dataclasses import dataclass, field

import numpy as np

from . import planner as P
from . import timing
from .geo import LocalFrame
from .vehicle import AUTO

TICK = 0.25
PAUSE_CONTINUE = 193
AWAY_M = 3.0                # a paused drone further than this from its line was moved
LOOK_S = np.arange(0.0, 6.5, 0.5)
STALE_S = 1.5               # no position for this long: go by the plan instead (telemetry comes 4 times a second)
AGAIN_S = 3.0               # repeat a slow-down or stop this often while it lasts


def track_of(items: list[P.MissionItem], frame: LocalFrame, offset: float = 0.0) -> timing.Track | None:
    """The timed part of a mission, from the start hold to above the landing spot."""
    n = next((k for k, it in enumerate(items) if it.kind == "start_hold"), None)
    if n is None:
        return None
    here = (*frame.to_xy(items[n].lat, items[n].lon), items[n].alt)
    speed = next((it.p2 for it in reversed(items[:n]) if it.command == P.DO_CHANGE_SPEED), 5.0)
    legs = []
    for k, it in enumerate(items[n + 2:], n + 3):
        if it.command == P.DO_CHANGE_SPEED:
            speed = it.p2
        elif it.command == P.NAV_WAYPOINT:
            to = (*frame.to_xy(it.lat, it.lon), it.alt)
            if math.dist(here, to) > 0.01:
                legs.append(timing.Leg(here, to, speed, item=k))
                here = to
        elif it.command == 93 and it.p1 > 0:
            legs.append(timing.Leg(here, here, speed, wait=it.p1, item=k))
        elif it.kind == "land_hold" or it.command == P.NAV_LAND:
            break
    return timing.Track(legs, offset) if legs else None


@dataclass
class Flyer:
    sysid: int
    track: timing.Track
    hold: int                              # mission item that waits for the start
    phase: str = "coming"                  # coming, ready, starting, flying, done, off
    s: float = 0.0
    t: float = 0.0
    pace: float = 1.0
    speed: float | None = None             # what it was last told to fly, None = as in its mission
    held: bool = False
    wind: float = 1.0                      # part of its speed it really makes, less than 1 into a strong wind
    seq: int = 0
    sent: float = 0.0
    on: int = 0                            # mission item `wind` was measured on
    timed: bool = False                    # rate has been measured
    rate: float = 1.0                      # flight seconds per second on the clock
    seen: tuple | None = None              # (time, t) of its last position
    mark: tuple = (0.0, 0.0)               # an earlier one, to measure the rate from
    since: float | None = None             # when it began to give way
    waiting_for: int | None = None
    told: bool = False
    job: asyncio.Task | None = None


@dataclass
class Run:
    frame: LocalFrame
    flyers: dict[int, Flyer]
    regions: list
    started: bool = False
    closest: float = math.inf
    gave_way: int = 0
    note: str = ""


class CrossGrid:
    def __init__(self, core, tasks):
        self.core, self.tasks = core, tasks
        self.runs: dict[str, Run] = {}

    # ------------------------------------------------------------- status
    def status(self) -> dict:
        out = {}
        for k, r in self.runs.items():
            L = self.tasks.layers.get(k)
            if not L or L.status != "running":
                continue
            fl = [f for f in r.flyers.values() if f.phase not in ("off", "done")]
            if not r.started:
                here = sum(f.phase == "ready" for f in fl)
                out[k] = {"phase": "waiting to start together", "note": f"{here} of {len(fl)} in place"}
                continue
            slow = [f for f in fl if f.phase == "flying" and f.pace < 1 and f.waiting_for is not None]
            if slow:
                note = ", ".join(f"{self._name(f.sysid)} gives way to {self._name(f.waiting_for)}" for f in slow)
                out[k] = {"phase": "flying together", "note": note}
            elif fl:
                out[k] = {"phase": "flying together", "note": "on time"}
        return out

    def _name(self, s):
        v = self.core.vehicles.get(s)
        return (v and v.name) or f"Drone {s}"

    # ------------------------------------------------------------- loop
    async def loop(self):
        while True:
            await asyncio.sleep(TICK)
            for L in list(self.tasks.layers.values()):
                if L.status == "running" and L.info.get("timing"):
                    try:
                        self.tick(L)
                    except Exception as e:             # never let one plan stop the watch over the others
                        self.core.event("error", f"Cross grid timing stopped working for '{L.name}': {e}. Pause the drones")
                elif L.id in self.runs:
                    self._end(L)
            for k in [k for k in self.runs if k not in self.tasks.layers]:
                del self.runs[k]

    def _end(self, L):
        r = self.runs.pop(L.id)
        if r.started and r.closest < 1000:
            self.core.event("info", f"'{L.name}': closest two drones came was {r.closest:.0f} m")

    def _begin(self, L) -> Run:
        frame = LocalFrame(*L.area[0])
        off = L.info["timing"]["offsets"]
        flyers = {}
        for s in L.drones:
            items = L.missions.get(s, [])
            tr = track_of(items, frame, float(off.get(str(s), 0)))
            if tr:
                flyers[s] = Flyer(s, tr, next(n for n, it in enumerate(items, 1) if it.kind == "start_hold"))
        return Run(frame, flyers, timing.regions({s: f.track for s, f in flyers.items()}))

    def tick(self, L):
        r = self.runs.get(L.id)
        if r is None:
            r = self.runs[L.id] = self._begin(L)
        clock = time.monotonic()
        for f in r.flyers.values():
            self._follow(L, r, f, clock)
        if not r.started:
            left = [f for f in r.flyers.values() if f.phase != "off"]
            if left and all(f.phase == "ready" for f in left):
                r.started = True
                gone = [f.sysid for f in r.flyers.values() if f.phase == "off"]
                self.core.event("warn" if gone else "info", f"'{L.name}': all in place, starting together" +
                                (f" without drone {', '.join(map(str, gone))}. Those lines are not flown" if gone else ""))
        if r.started:
            self._send_off(L, r)
            self._keep_apart(L, r, clock)

    # ------------------------------------------------------------- where everybody is
    def _xyz(self, r, v):
        return (*r.frame.to_xy(v.lat, v.lon), v.alt)

    def _follow(self, L, r, f: Flyer, clock):
        v = self.core.vehicles.get(f.sysid)
        if f.phase in ("off", "done"):
            return
        if v is None or v.excluded or v.task != L.id:
            self._leave(f)
            return
        if self._silent(v, clock):
            if f.phase == "flying" and f.seen:          # as planned, from where it last was
                f.t = min(f.track.duration, f.seen[1] + (clock - f.seen[0]) * f.rate * f.pace)
                f.s = float(f.track.s_at(f.t))
                if f.t >= f.track.duration:
                    f.phase = "done"
            elif f.phase == "ready":
                f.phase = "coming"
            return
        if f.phase in ("coming", "ready"):
            items = L.missions[f.sysid]
            if v.mode == AUTO and v.mission_seq == f.hold + 1:
                v.excluded = "waited too long for the others"
                self.core.event("warn", "Waited too long for the others: flying home", f.sysid)
                self._leave(f)
                return
            if v.airborne and v.took_off and v.mode != AUTO and not v.paused:
                self._leave(f)                           # sent home or told to land
                return
            gate = (*r.frame.to_xy(items[f.hold - 1].lat, items[f.hold - 1].lon), items[f.hold - 1].alt)
            there = (v.mode == AUTO and not v.paused and v.mission_seq == f.hold and v.groundspeed < 1
                     and math.dist(self._xyz(r, v), gate) < 3)
            f.phase = "ready" if there else "coming"
            return
        if f.phase == "starting":
            return
        if v.mode != AUTO and not v.paused:
            # Resume puts it back in AUTO a moment after it stops being paused
            if f.pace == 0 and f.speed is None and not v.excluded and clock - f.sent < 6 and v.mode not in (6, 9):
                return
            self._leave(f)
            return
        if v.task_state == "landed" or v.mission_seq > f.track.legs[-1].item:
            f.phase, f.s, f.t = "done", f.track.length, f.track.duration
            return
        s = f.track.progress(v.mission_seq, self._xyz(r, v), f.s)
        t = float(f.track.t_at(s))
        if v.paused or f.pace < 0.2 or not f.seen:
            f.seen = f.mark = (v.pos_time, t)
        else:
            f.seen = (v.pos_time, t)
            if v.pos_time > f.mark[0] + 1:             # 1 in real flight, more when a simulation runs fast
                rate = (t - f.mark[1]) / (v.pos_time - f.mark[0]) / f.pace
                rate = min(max(rate, 0.5), 20.0)
                f.rate += (0.3 if f.timed else 1.0) * (rate - f.rate)
                f.timed = True
                f.mark = f.seen
        due = float(f.track.s_at(t + 0.5) - f.track.s_at(t - 0.5)) * f.pace
        if v.mission_seq != f.on:
            f.on, f.wind = v.mission_seq, 1.0
        elif due > 1.5 and f.pace >= 0.2 and clock - f.sent > 2 and not f.track.turning(t):
            f.wind += 0.4 * (min(1.0, max(0.1, v.groundspeed / due)) - f.wind)
        # the position is up to a quarter of a second old
        f.t = t if v.paused or f.held else min(f.track.duration, t + max(0.0, clock - v.pos_time) * f.rate * f.pace)
        f.s = float(f.track.s_at(f.t)) if f.t > t else s

    @staticmethod
    def _silent(v, clock) -> bool:
        return not v.connected or v.lat is None or clock - v.pos_time > STALE_S

    def _leave(self, f):
        f.phase, f.waiting_for = "off", None

    # ------------------------------------------------------------- the start
    def _now(self, r) -> dict[int, timing.Now]:
        out, clock = {}, time.monotonic()
        for f in r.flyers.values():
            if f.phase in ("off", "done"):
                continue
            v = self.core.vehicles[f.sysid]
            pace = 0.0 if v.paused or f.phase in ("ready", "coming") else f.pace * f.wind
            out[f.sysid] = timing.Now(f.s, f.t, pace, self._silent(v, clock) and f.phase == "flying")
        return out

    def _send_off(self, L, r):
        waiting = [f for f in r.flyers.values() if f.phase == "ready"]
        if not waiting:
            return
        going = [f.track.offset + f.t for f in r.flyers.values() if f.phase in ("starting", "flying")]
        clock = max(going) if going else min(f.track.offset for f in waiting)
        now = self._now(r)
        for f in waiting:
            if f.track.offset > clock + 0.3:
                continue
            now[f.sysid].pace = 1.0
            pace, _ = timing.allowed_pace(f.sysid, now, {s: x.track for s, x in r.flyers.items()}, r.regions)
            if pace > 0:
                f.phase, f.pace = "starting", 1.0
                f.job = asyncio.ensure_future(self._start(L, f))

    async def _start(self, L, f):
        v = self.core.vehicles[f.sysid]
        # the item after the flight home, not the first move: photos may start in between
        ok = v.mode == AUTO and not v.paused and await self.core.set_current(f.sysid, f.hold + 2, passing=8)
        f.seq = v.mission_seq
        f.seen = None
        f.phase = "flying" if ok or v.mission_seq > f.hold + 1 else "coming"      # tried again when it is seen waiting
        if f.phase == "flying":
            v.task_state = "executing"

    # ------------------------------------------------------------- keeping apart
    def _strangers(self, r) -> list[tuple[int, np.ndarray]]:
        """Drones whose flight can't be read from the plan: (drone, where it will be over the next seconds)."""
        out = []
        for f in r.flyers.values():
            v = self.core.vehicles.get(f.sysid)
            if v is None or self._silent(v, time.monotonic()) or not v.airborne or v.alt < 2:
                continue
            moved = v.paused and f.phase == "flying" and math.dist(self._xyz(r, v), f.track.pos_at(f.t)) > AWAY_M
            if f.phase == "off" or moved:
                p = np.array(self._xyz(r, v))
                out.append((f.sysid, p + LOOK_S[:, None] * np.array([v.vy, v.vx, -v.vz])))
        return out

    def _blocked(self, f, strangers) -> int | None:
        ahead = f.track.pos_at(f.t + LOOK_S)
        for s, p in strangers:
            if s == f.sysid:
                continue
            d = np.hypot(*(ahead - p)[:, :2].T)
            d = np.where(np.abs(ahead[:, 2] - p[:, 2]) < timing.LEVEL_GAP + 1.5, d, np.inf)
            if d.min() < timing.LIVE_GAP + 2 and (np.argmin(d) > 0 or d[-1] <= d[0] + 0.1):
                return s
        return None

    def _keep_apart(self, L, r, clock):
        now, tracks = self._now(r), {s: f.track for s, f in r.flyers.items()}
        strangers = self._strangers(r)
        up = [(f, self.core.vehicles[f.sysid]) for f in r.flyers.values() if f.phase == "flying"]
        for i, (f, v) in enumerate(up):                  # for the record
            for g, w in up[i + 1:]:
                if not self._silent(v, clock) and not self._silent(w, clock) and abs(v.alt - w.alt) < timing.LEVEL_GAP:
                    r.closest = min(r.closest, math.dist(self._xyz(r, v)[:2], self._xyz(r, w)[:2]))
        for f, v in up:
            if v.paused or v.mode != AUTO:
                f.speed, f.held, f.pace, f.sent, f.since = None, False, 0.0, clock, None
                f.waiting_for = None
                continue
            if self._silent(v, clock):
                continue
            items = L.missions[f.sysid]
            if v.mission_seq != f.seq:                   # a speed in the mission replaces the one sent from here
                if any(it.command == P.DO_CHANGE_SPEED for it in items[min(f.seq, v.mission_seq) - 1:v.mission_seq - 1]):
                    f.speed = None
                f.seq = v.mission_seq
            planned = next((l.speed for l in f.track.legs if l.item == v.mission_seq), f.track.legs[-1].speed)
            pace, who = timing.allowed_pace(f.sysid, now, tracks, r.regions)
            blocked = self._blocked(f, strangers)
            if blocked is not None:
                pace, who = 0.0, blocked
            now[f.sysid].pace = f.pace = pace
            f.waiting_for = who if pace < 1 else None
            if pace < 1 and f.since is None:
                f.since, f.told = clock, False
                r.gave_way += 1
            elif pace == 1:
                if f.told:
                    self.core.event("info", "Way is clear: carrying on", f.sysid)
                f.since, f.told = None, False
            if pace == 0 and not f.told and clock - f.since > 5:
                f.told = True
                self.core.event("warn", f"Holding: {self._name(who)} is in the way", f.sysid)
            self._command(f, v, pace, max(0.25, round(pace * planned, 2)), planned, clock)

    def _command(self, f, v, pace, speed, planned, clock):
        if f.job and not f.job.done():
            return
        have = f.speed if f.speed is not None else planned
        moving_on = pace > 0 and f.held
        stop = pace == 0 and (not f.held or (clock - f.sent > AGAIN_S and v.groundspeed > 0.5))
        change = pace > 0 and (abs(speed - have) > 0.05 or (pace < 1 and clock - f.sent > AGAIN_S))
        if not (stop or moving_on or change):
            return
        f.sent = clock
        f.job = asyncio.ensure_future(self._tell(f, stop, moving_on, speed if change or moving_on else None))

    async def _tell(self, f, stop, moving_on, speed):
        c = self.core
        if stop:
            f.held = await c.command(f.sysid, PAUSE_CONTINUE, 0) == 0
            if not f.held and await c.set_speed(f.sysid, 0.25):       # not possible just now: crawl and ask again
                f.speed = 0.25
            return
        if speed is not None and await c.set_speed(f.sysid, speed):
            f.speed = speed
        if moving_on and await c.command(f.sysid, PAUSE_CONTINUE, 1) == 0:
            f.held = False
