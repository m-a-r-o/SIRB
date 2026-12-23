"""Formation flying driven from the ground station: the same method as
Mission Planner's Swarm → Formation, with a few safety improvements.

Every follower gets a slot (right, forward, up metres from the leader). Ten
times a second swarmctl sends each follower a GUIDED target: the leader's
position plus its slot, turned with the leader's heading, with the leader's
velocity as feed-forward so followers don't lag behind.

Differences from Mission Planner:
  * the leader's position is predicted forward by its age, so radio delay
    doesn't make followers trail behind;
  * yaw goes in the same packet as the position (Mission Planner sends a
    separate CONDITION_YAW command up to 10 times a second);
  * the slot can turn with the leader's heading, its direction of travel, or
    stay fixed to north (a leader yawing on the spot no longer swings the
    whole formation round);
  * the leader's speed is capped (default 5 m/s) and followers may fly a
    margin faster, so they can always regain their slot;
  * a minimum altitude, a slot-spacing check, and
    hold/stop when the leader's position is lost or it lands;
  * the shape can be changed in flight, on paths checked for collisions
    before and during the move (separation.py).
"""
from __future__ import annotations

import itertools
import math
import time

from ..geo import LocalFrame, offset_ll
from ..separation import Drone, Refused, Transition, plan, settled, stop_closing, turn
from ..vehicle import GUIDED
from . import MIN_SEPARATION_M, Behavior, Param, register
from .shapes import SHAPES, icons, slots

MAX_ALT = 120.0
STALE_S = 1.5               # while forming up or changing shape, positions older than this freeze it
WATCH_M = 100.0             # drones outside the formation are watched within this distance of it


@register
class Formation(Behavior):
    name = "Formation (ground-driven)"
    description = ("Followers keep their slot around the leader. Fly the leader with its RC transmitter, a mission "
                   "or Fly here. swarmctl steers the followers 10 times a second (Mission Planner's method).")
    rate_hz = 10.0

    leader_speed = Param(float, 5.0, unit="m/s", min=0, max=15, label="Leader speed cap",
                         help="Caps the leader while the formation runs (formations hold best at 2–5 m/s). "
                              "0 = no cap. Restored when stopped.")
    turn_with = Param(str, "leader heading", label="Slots turn with",
                      help="leader heading | direction of travel | north (fixed)")
    yaw = Param(str, "same as leader", label="Follower yaw", help="same as leader | direction of travel")
    feed_forward = Param(bool, True, label="Use leader velocity",
                         help="Send the leader's velocity with each target so followers keep up")
    gain = Param(float, 0.5, unit="1/s", min=0, max=2, label="Slot correction gain",
                 help="Extra velocity per metre of slot error, on top of the leader's velocity. ArduCopter alone "
                      "trails a moving target by about 1.5 s; this closes the gap. 0 = Mission Planner behaviour")
    min_alt = Param(float, 5.0, unit="m", min=2, label="Minimum altitude",
                    help="Followers never go below this, even if the leader descends")
    catch_up = Param(float, 3.0, unit="m/s", min=1, max=10, label="Catch-up margin",
                     help="Followers may fly this much faster than the leader's speed cap to regain their slot")

    change: Transition | None = None         # forming up or changing shape, in progress or frozen
    changing_to: str | None = ""             # the shape, or None while forming up: everyone to its own slot
    _latency = 0.0

    @classmethod
    def describe(cls):
        return {**super().describe(), "shapes": icons()}

    def setup(self, swarm):
        self._basis = None
        mode = self.turn_with.lower()
        if not any(k in mode for k in ("leader", "travel", "north")):
            raise ValueError(f"Slots turn with: unknown choice '{self.turn_with}'")
        # The drones can be anywhere, so nobody flies to its slot until everyone's path is planned.
        self._form_up(swarm.member_ids)

    def _heading(self, L) -> float:
        mode = self.turn_with.lower()
        if "north" in mode:
            return 0.0
        if "travel" in mode:
            if L.speed > 1.0:
                self._basis = math.degrees(math.atan2(L.ve, L.vn)) % 360
            return self._basis if self._basis is not None else L.heading
        return L.heading

    def tick(self, swarm, dt):
        L = swarm.leader_now()
        if L is None:
            return
        h = self._heading(L)
        if self.change:
            self._tick_change(swarm, L, h, dt)
            return
        base_vel = (L.vn, L.ve, L.vd) if self.feed_forward else None
        yaw = L.heading if self.yaw.lower().startswith("same") else None
        behind = []
        for f in swarm.followers:
            lat, lon, alt = swarm.slot(L, swarm.offsets.get(f.sysid, (0.0, 0.0, 0.0)), h)
            alt = max(alt, self.min_alt)
            vel = base_vel
            if vel is not None and self.gain > 0 and f.lat is not None:
                # slot error (north, east, down) -> correction velocity, capped at the catch-up margin
                d = swarm.distance(f.lat, f.lon, lat, lon)
                b = math.radians(swarm.bearing(f.lat, f.lon, lat, lon))
                behind.append((d * math.cos(b), d * math.sin(b)))
                cn, ce, cd = d * math.cos(b) * self.gain, d * math.sin(b) * self.gain, (f.alt - alt) * self.gain
                mag = math.sqrt(cn * cn + ce * ce + cd * cd)
                cap = self.catch_up
                if mag > cap:
                    cn, ce, cd = cn * cap / mag, ce * cap / mag, cd * cap / mag
                vel = (vel[0] + cn, vel[1] + ce, vel[2] + cd)
            if yaw is None and f.lat is not None and swarm.distance(f.lat, f.lon, lat, lon) > 3:
                fyaw = swarm.bearing(f.lat, f.lon, lat, lon)
            else:
                fyaw = yaw
            swarm.goto(f, lat, lon, alt, vel=vel, yaw=fyaw)
        self._learn_latency(L, behind)

    # ------------------------------------------------------------ forming up
    def _form_up(self, ids):
        """Hold everyone where they are, then fly each to its own slot along planned paths."""
        self.changing_to = None
        self.change = Transition.settle(ids, catch_up=self.catch_up, gain=self.gain, latency=self._latency)

    @property
    def forming(self) -> bool:
        return self.change is not None and self.changing_to is None

    def form_up(self, swarm) -> dict:
        """Continue forming up after a freeze, from where the drones are now."""
        if not self.forming or self.change.state != "frozen":
            return self._refusal(["Nothing to continue."])
        result, p = self._plan(swarm, None)
        if p is None:
            return result
        self._form_up([i for i in swarm.member_ids if i not in swarm.dropped])
        return {**result, "started": True}

    def preview(self, swarm):
        if swarm.leader_now() is None:
            return None
        result, _ = self._plan(swarm, None, started=False)
        return result

    def _own_slots(self, swarm, L) -> dict:
        """Each follower's slot (right, forward, up), raised to the minimum altitude as in normal flight."""
        return {i: (r, f, max(u, self.min_alt - L.alt)) for i, (r, f, u) in swarm.offsets.items()}

    # ------------------------------------------------------------ changing shape in flight
    def _drone(self, v, frame, L, ground, problem="") -> Drone:
        """A vehicle as separation.py sees it: metres from the leader now, using its last velocity.
        `ground` is the height above sea level of the leader's home."""
        if not problem:
            if not v.connected:
                problem = "lost its link"
            elif v.lat is None or time.monotonic() - v.pos_time > STALE_S:
                problem = "has a stale position"
        if v.lat is None:
            return Drone(v.sysid, (0.0, 0.0, 0.0), problem=problem)
        k = min(time.monotonic() - v.pos_time, 1.0)
        x, y = frame.to_xy(v.lat, v.lon)
        return Drone(v.sysid, (x + v.vy * k, y + v.vx * k, v.alt - v.vz * k - L.alt), (v.vy, v.vx, -v.vz),
                     v.amsl - v.alt - ground, problem)

    def _around(self, swarm, L, started=True):
        """(leader, followers by id, drones outside the formation) around the leader's position now."""
        frame, ground = LocalFrame(L.lat, L.lon), swarm.leader.amsl - swarm.leader.alt
        leader = Drone(swarm.leader_id, (0.0, 0.0, 0.0), (L.ve, L.vn, -L.vd),
                       problem="is paused" if swarm.leader.paused else "")
        followers, others = {}, []
        for v in swarm.core.vehicles.values():
            if v.sysid == swarm.leader_id:
                continue
            if v.sysid in swarm.member_ids and v.sysid not in swarm.dropped:
                why = ("was taken over" if v.excluded else "is paused" if v.paused else
                       "is not flying in GUIDED" if started and v.connected and
                       (v.mode != GUIDED or v.flight_state != "Flying")
                       else "")
                followers[v.sysid] = self._drone(v, frame, L, ground, why)
            elif v.landed_state != 1 and v.lat is not None:     # not known to be on the ground
                d = self._drone(v, frame, L, ground)
                if math.hypot(d.pos[0], d.pos[1]) < WATCH_M + self._reach(swarm):
                    others.append(d)
        return leader, followers, others

    @staticmethod
    def _reach(swarm):
        return max((math.hypot(o[0], o[1]) for o in swarm.offsets.values()), default=0.0)

    def change_shape(self, swarm, shape: str, commit: bool = True) -> dict:
        """Change to `shape` from where the drones are now. Returns the paths for the map, or the problems
        that rule it out. Without commit it is only a preview."""
        if self.forming and self.change.state != "frozen":
            return self._refusal(["Wait until everyone is in place."])
        if commit and self.change and self.change.state != "frozen" and not self.change.arrived:
            return self._refusal(["Wait for the current change to finish."])
        if shape not in SHAPES:
            raise ValueError(f"Unknown shape {shape}")
        result, p = self._plan(swarm, shape)
        if p is None or not commit:
            return result
        L = swarm.leader_now()
        leader, followers, _ = self._around(swarm, L)
        heading = self._heading(L)
        kw = dict(catch_up=self.catch_up, heading=heading, gain=self.gain,
                  latency=self._latency)
        # after a sharp turn the followers may still be swinging round: stop them first, then plan again
        ready = settled(leader, list(followers.values()))
        self.change = Transition(p, **kw) if ready else Transition.settle(followers, **kw)
        self.changing_to = shape
        swarm.goals = {}
        swarm.log(f"changing to {SHAPES[shape]}" + (", passing at different heights" if p.by_height else ""))
        return {**result, "started": True}

    def _plan(self, swarm, shape: str | None, started=True):
        """(answer for the UI, Plan or None). `shape` None: everyone to its own slot. Before the formation has
        started, followers need not be in GUIDED yet."""
        no = lambda *a: (self._refusal(*a), None)
        if shape and getattr(swarm, "mission", None):
            return no(["This formation is flying a mission planned for its shape."])
        L = swarm.leader_now()
        if started and swarm.state != "running" or L is None:
            return no(["The leader's position is not available."])
        heading = self._heading(L)
        leader, followers, others = self._around(swarm, L, started)
        problems = [f"#{d.id} {d.problem}" for d in [leader, *followers.values()] if d.problem]
        problems += [f"#{d.id} nearby {d.problem}" for d in others
                     if d.problem and math.hypot(d.pos[0], d.pos[1]) < self._reach(swarm) + 15]
        if problems or not followers:
            return no(problems or ["No followers to move."])

        own = self._own_slots(swarm, L)
        if shape:
            spacing = max(MIN_SEPARATION_M, float(swarm.layout.get("spacing") or 8))
            goal = [(x, y, 0.0) for x, y in slots(shape, len(followers), spacing)]
            heights = {i: swarm.offsets.get(i, (0, 0, 0))[2] for i in followers}   # everyone keeps its own height
        else:
            goal = [own[i] for i in followers]
            heights = {i: own[i][2] for i in followers}
        floor, ceiling = self.min_alt - L.alt, MAX_ALT - L.alt
        problems = [f"#{i} would be outside {self.min_alt:g}–{MAX_ALT:g} m above home" for i, z in heights.items()
                    if not floor <= z <= ceiling]
        if problems:
            return no(problems)

        def local(d, vel=(0.0, 0.0, 0.0)):
            return Drone(d.id, turn(d.pos, -heading), turn(vel, -heading), d.bias)
        try:
            p = plan([local(d) for d in followers.values()], goal,
                     [local(leader)] + [local(d, tuple(a - b for a, b in zip(d.vel, leader.vel))) for d in others],
                     speed=0.6 * self.catch_up, heights=heights, floor=floor, ceiling=ceiling, keep=not shape)
        except Refused as e:
            names = [f"#{c.a} and #{c.b} would pass {c.gap:.1f} m apart" for c in e.conflicts]
            return no(["No safe path. " + ", ".join(names[:3])],
                          sorted({i for c in e.conflicts for i in (c.a, c.b)}))
        places = [(0.0, 0.0, 0.0), *p.end.values()]
        if any(math.dist(a, b) < MIN_SEPARATION_M - 1e-6 for a, b in itertools.combinations(places, 2)):
            return no([f"Slots would be less than {MIN_SEPARATION_M:g} m apart. Use a wider spacing."])

        paths = []
        for i, end in p.end.items():
            d, to = followers[i], turn(end, heading)
            paths.append({"sysid": i, "from": offset_ll(L.lat, L.lon, d.pos[1], d.pos[0]),
                          "to": offset_ll(L.lat, L.lon, to[1], to[0])})
        return {"started": False, "problems": [], "conflicts": [], "paths": paths, "by_height": p.by_height,
                "gap": round(p.gap, 1), "seconds": round(p.duration)}, p

    def _learn_latency(self, L, behind):
        """How many seconds the followers trail the leader's motion, averaged over steady flight. `behind`
        holds each follower's (north, east) distance to its slot."""
        if L.speed < 2 or not behind or max(math.hypot(*b) for b in behind) > 4:
            return                          # hovering, joining or swinging round: says nothing about delay
        trail = sum(n * L.vn + e * L.ve for n, e in behind) / len(behind) / L.speed ** 2
        self._latency += 0.05 * (trail - self._latency)

    @staticmethod
    def _refusal(problems, conflicts=()):
        return {"started": False, "problems": problems, "conflicts": list(conflicts), "paths": []}

    def _tick_change(self, swarm, L, heading, dt):
        change = self.change
        leader, followers, others = self._around(swarm, L)
        was = change.state
        if was == "settling" and not any(d.problem for d in followers.values()) and \
                settled(leader, list(followers.values())):
            result, p = self._plan(swarm, self.changing_to)
            if p:
                self.change = change = Transition(p, catch_up=self.catch_up, heading=heading, gain=self.gain,
                                                  latency=change.latency)
            else:
                change.freeze(" ".join(result["problems"]))
        if self.forming:
            swarm.goals = {i: swarm.slot(L, o, heading) for i, o in self._own_slots(swarm, L).items() if i in followers}
        orders = change.step(dt, leader, followers, others, heading)
        if change.state == "frozen" and was != "frozen":
            self._warn_frozen(swarm)
        # If the leader comes down, the whole group stays up together, so drones keep the heights between them.
        lift = max([0.0, *(self.min_alt - L.alt - place[2] for place, _ in orders.values())])
        for i, (place, vel) in orders.items():
            v, alt = swarm.core.vehicles[i], L.alt + place[2] + lift
            vel = tuple(a + b for a, b in zip(leader.vel, vel))
            if lift:        # the speed must not pull it down with the leader either
                up = max(-self.catch_up, min(self.catch_up, self.gain * (alt - v.alt)))
                vel = stop_closing(followers[i], (vel[0], vel[1], up), [leader, *followers.values(), *others])
            lat, lon = offset_ll(L.lat, L.lon, place[1], place[0])
            swarm.goto(v, lat, lon, alt, vel=(vel[1], vel[0], -vel[2]),
                       yaw=L.heading if self.yaw.lower().startswith("same") else None)
        if change.state == "done" and self.forming:
            self._formed(swarm, L, change)
        elif change.state == "done":
            swarm.offsets.update(change.plan.end)
            swarm.layout["shape"] = self.changing_to
            swarm.altitude_revision += 1
            self.change = None
            swarm.log(f"{SHAPES[self.changing_to]} reached. Closest pair {change.min_gap:.1f} m")

    def _formed(self, swarm, L, change):
        own = self._own_slots(swarm, L)
        if any(abs(own[i][2] - p[2]) > 0.5 for i, p in change.plan.end.items()):
            self._form_up(change.plan.end)      # the leader climbed away from the minimum altitude meanwhile
            return
        self.change, swarm.goals = None, {}
        swarm.log(f"everyone in place. Closest pair {change.min_gap:.1f} m")

    def _warn_frozen(self, swarm):
        if self.forming:
            swarm.log(f"forming up stopped: {self.change.reason}. Followers hold. Continue when it is clear", "warn")
            return
        swarm.log(f"shape change frozen: {self.change.reason}. Followers keep their places. "
                  "Pick a shape to continue", "warn")

    def _freeze(self, swarm, reason):
        if self.change and self.change.state in ("settling", "moving"):
            self.change.freeze(reason)
            self._warn_frozen(swarm)

    def on_pause(self, swarm, sysids):
        self._freeze(swarm, ", ".join(f"#{s}" for s in sysids) + " paused")

    def on_resume(self, swarm, sysids):
        if self.change is None:         # it may have drifted, or the formation moved on: no straight dash back
            self._form_up([i for i in swarm.member_ids if i not in swarm.dropped])

    def on_follower_dropped(self, swarm, sysid, reason):
        self._freeze(swarm, f"#{sysid} {reason}")

    def on_leader_lost(self, swarm):
        self._freeze(swarm, "leader position lost")

    def live(self, swarm):
        c = self.change
        out = {}
        if self.forming:
            out["join"] = {"state": c.state, "progress": round(c.progress, 2), "reason": c.reason}
            c = None
        if getattr(swarm, "mission", None):
            return out
        return {**out, "shape": swarm.layout.get("shape"),
                "change": {"to": self.changing_to, "state": c.state, "progress": round(c.progress, 2),
                           "reason": c.reason} if c else None}
