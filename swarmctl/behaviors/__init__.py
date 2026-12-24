"""Behaviors: live, closed-loop swarm control (formations, leader-follower, and
later custom maneuvers).

A behavior is a class with typed `Param`s (the UI builds its form from them)
and a `tick(swarm, dt)` method the engine calls at `rate_hz`. The engine does
the rest: checking the drones are ready, putting followers in GUIDED, Pause
and Resume, dropping a drone the pilot takes over, stopping when the leader
is lost or lands, and showing it all in the UI.

Minimal example (put it in ~/swarmctl/plugins/orbit.py and restart):

    from swarmctl.behaviors import Behavior, Param

    class Orbit(Behavior):
        name = "Orbit the leader"
        radius = Param(float, 15, unit="m", min=5)
        period = Param(float, 60, unit="s", min=10)

        def tick(self, swarm, dt):
            L = swarm.leader_now()                    # leader position, predicted to now
            for i, f in enumerate(swarm.followers):
                ang = 360 * (swarm.time / self.period + i / len(swarm.followers))
                lat, lon = swarm.offset(L.lat, L.lon, bearing=ang, distance=self.radius)
                swarm.goto(f, lat, lon, L.alt)

`swarm` is a BehaviorRun: see its methods below for everything a behavior can do.
"""
from __future__ import annotations

import asyncio
import inspect
import itertools
import json
import math
import time
from dataclasses import dataclass

from ..geo import bearing_deg, distance_m, offset_ll
from ..missions import Param
from ..vehicle import FOLLOW, GUIDED, LOITER, RTL, LAND

__all__ = ["Behavior", "Param", "BEHAVIORS", "BehaviorEngine", "BehaviorRun"]

LEADER_STALE_S = 1.5        # leader position older than this: followers hold
LEADER_LOST_S = 10.0        # ...and after this long the behavior stops, followers hover in GUIDED
MIN_SEPARATION_M = 3.0      # formation slots closer than this are refused


class Behavior:
    name = "Unnamed behavior"
    description = ""
    rate_hz = 10.0
    uses_leader = True          # the leader is flown by the pilot, a mission, or "Fly here"
    follower_mode = GUIDED      # mode followers are put in while the behavior runs
    uses_offsets = True         # the UI shows the formation editor

    def __init__(self, **values):
        self._values = {}
        for p in self.params():
            if p.name in values:
                self._values[p.name] = p.coerce(values[p.name])

    @classmethod
    def params(cls) -> list[Param]:
        out = []
        for klass in reversed(cls.__mro__):
            for v in vars(klass).values():
                if isinstance(v, Param) and v not in out:
                    out.append(v)
        return out

    def values(self) -> dict:
        return {p.name: getattr(self, p.name) for p in self.params()}

    @classmethod
    def describe(cls) -> dict:
        return {"name": cls.name, "description": cls.description, "uses_leader": cls.uses_leader,
                "uses_offsets": cls.uses_offsets, "params": [p.describe() for p in cls.params()]}

    # ---- hooks a behavior can override (setup/teardown may be async) ----
    def setup(self, swarm):
        """Called once before the first tick, after followers are in follower_mode."""

    def tick(self, swarm, dt: float):
        raise NotImplementedError

    def teardown(self, swarm):
        """Called when the behavior stops, before followers are told to hover in place."""

    def on_pause(self, swarm, sysids):
        pass

    def on_resume(self, swarm, sysids):
        pass

    def on_follower_dropped(self, swarm, sysid: int, reason: str):
        pass

    def on_leader_lost(self, swarm):
        """Called when the leader's position is lost, before followers are told to hold."""

    def preview(self, swarm) -> dict | None:
        """What starting would do from where the drones are now, for the check before Start: `problems` that
        rule it out, and `paths` for the map. None if there is nothing to say. Commands nothing."""

    def live(self, swarm) -> dict:
        """Extra state for the UI while the behavior runs."""
        return {}


BEHAVIORS: dict[str, type[Behavior]] = {}


def register(cls):
    BEHAVIORS[cls.name] = cls
    return cls


@dataclass
class LeaderState:
    lat: float
    lon: float
    alt: float
    heading: float
    vn: float
    ve: float
    vd: float
    age: float

    @property
    def speed(self):
        return math.hypot(self.vn, self.ve)


class BehaviorRun:
    """One running behavior. Passed to the behavior's methods as `swarm`."""
    _ids = itertools.count(1)

    def __init__(self, engine, behavior: Behavior, leader: int | None, followers: list[int],
                 offsets: dict[int, tuple[float, float, float]], run_id: str | None = None):
        self.engine = engine
        self.core = engine.core
        self.behavior = behavior
        self.id = run_id or f"b{next(self._ids)}"
        self.leader_id = leader
        self.member_ids = list(followers)
        self.offsets = offsets
        self.layout: dict = {}                # shape and spacing it was set up with, if known
        self.state = "starting"
        self.reason = ""
        self.altitude_revision = 0
        self.route = None
        self.started = time.monotonic()
        self.time = 0.0                       # behavior time: frozen while the whole run is paused
        self.dropped: dict[int, str] = {}
        self.targets: dict[int, tuple] = {}   # sysid -> (lat, lon, alt) last sent, for the UI
        self.goals: dict[int, tuple] = {}     # while forming up: the final slots, which errors are measured from
        self.task: asyncio.Task | None = None
        self.leader_lost_since: float | None = None
        self.leader_was_airborne = False
        self.changed: list[tuple[int, str]] = []    # (sysid, param) changed for this run

    # ------------------------------------------------------------ for behaviors
    @property
    def leader(self):
        return self.core.vehicles.get(self.leader_id) if self.leader_id is not None else None

    @property
    def followers(self):
        """Followers being controlled right now (not paused, dropped or out of contact)."""
        out = []
        for s in self.member_ids:
            v = self.core.vehicles.get(s)
            if v and s not in self.dropped and not v.paused and v.connected:
                out.append(v)
        return out

    def leader_now(self) -> LeaderState | None:
        """Leader position predicted to this moment from its last report and velocity."""
        L = self.leader
        if L is None or L.lat is None:
            return None
        age = time.monotonic() - L.pos_time
        k = min(age, 1.0)
        lat, lon = offset_ll(L.lat, L.lon, L.vx * k, L.vy * k)
        return LeaderState(lat, lon, L.alt - L.vz * k, L.heading, L.vx, L.vy, L.vz, age)

    @staticmethod
    def offset(lat, lon, *, north=0.0, east=0.0, bearing=None, distance=0.0):
        if bearing is not None:
            north += distance * math.cos(math.radians(bearing))
            east += distance * math.sin(math.radians(bearing))
        return offset_ll(lat, lon, north, east)

    distance = staticmethod(distance_m)
    bearing = staticmethod(bearing_deg)

    def goto(self, v, lat, lon, alt, vel=None, yaw=None):
        """Send one GUIDED target to a follower. vel = (north, east, down) m/s feed-forward."""
        if v.sysid in self.dropped or v.paused or v.excluded:
            return
        self.core.goto(v.sysid, lat, lon, alt, vel, yaw)
        self.targets[v.sysid] = (lat, lon, alt)

    def slot(self, L: LeaderState, offset, heading_deg: float):
        """Where a slot (right, forward, up) is, around the leader facing heading_deg."""
        right, fwd, up = offset
        h = math.radians(heading_deg)
        north = fwd * math.cos(h) - right * math.sin(h)
        east = fwd * math.sin(h) + right * math.cos(h)
        lat, lon = offset_ll(L.lat, L.lon, north, east)
        return lat, lon, L.alt + up

    def hold(self, v):
        """Stop a follower where it is (still in GUIDED)."""
        if v.lat is not None:
            self.goto(v, v.lat, v.lon, v.alt, vel=(0, 0, 0))

    def log(self, text, level="info", sysid=None):
        self.core.event(level, f"{self.behavior.name}: {text}", sysid)

    def drop(self, sysid: int, reason: str):
        """Take a follower out of the behavior (it stays in its current mode)."""
        if sysid in self.dropped:
            return
        self.dropped[sysid] = reason
        v = self.core.vehicles.get(sysid)
        if v and v.behavior == self.id:
            v.behavior = None
        self.targets.pop(sysid, None)
        self.log(f"dropped: {reason}", "warn", sysid)
        try:
            self.behavior.on_follower_dropped(self, sysid, reason)
        except Exception as e:  # a plugin bug must not stop the formation
            self.log(f"on_follower_dropped failed: {e}", "error")

    # ------------------------------------------------------------ for the UI
    def status(self) -> dict:
        fl = []
        for s in self.member_ids:
            v = self.core.vehicles.get(s)
            t = self.goals.get(s) or self.targets.get(s)
            err = None
            if v and t and v.lat is not None:
                err = round(math.hypot(distance_m(v.lat, v.lon, t[0], t[1]), v.alt - t[2]), 1)
            st = "dropped" if s in self.dropped else ("paused" if v and v.paused else
                                                      ("no link" if v and not v.connected else "following"))
            fl.append({"sysid": s, "state": st, "reason": self.dropped.get(s, ""), "error_m": err,
                       "target": list(t) if t else None, "offset": list(self.offsets.get(s, (0, 0, 0)))})
        return {"id": self.id, "kind": self.behavior.name, "leader": self.leader_id, "state": self.state,
                "altitude_revision": self.altitude_revision,
                "route": self.route if self.state == "running" else None,
                "reason": self.reason, "params": self.behavior.values(), "followers": fl,
                "live": self.behavior.live(self) if self.state in ("running", "holding") else {},
                "running_s": round(time.monotonic() - self.started)}


class BehaviorEngine:
    def __init__(self, core, safety):
        self.core, self.safety = core, safety
        self.runs: dict[str, BehaviorRun] = {}
        safety.hooks_pause.append(self._on_pause)
        safety.hooks_resume.append(self._on_resume)

    # ------------------------------------------------------------ queries
    def active(self) -> list[BehaviorRun]:
        return [r for r in self.runs.values() if r.state in ("starting", "running", "holding")]

    def run_of(self, sysid: int) -> BehaviorRun | None:
        for r in self.active():
            if sysid == r.leader_id or (sysid in r.member_ids and sysid not in r.dropped):
                return r
        return None

    def status(self) -> list[dict]:
        return [r.status() for r in self.runs.values()]

    # ------------------------------------------------------------ checks
    def check(self, kind: str, leader: int | None, followers: list[int], offsets: dict) -> list[str]:
        """Problems that stop the behavior starting (empty = good to go)."""
        cls = BEHAVIORS.get(kind)
        if cls is None:
            return [f"Unknown behavior {kind}"]
        c = self.core
        why = []
        if len(followers) != len(set(followers)) or leader in followers:
            return ["Each drone can have only one role in a formation."]
        if cls.uses_offsets and (set(offsets) != set(followers) or any(
                len(o) != 3 or not all(isinstance(x, (int, float)) and math.isfinite(x) for x in o)
                for o in offsets.values())):
            return ["Each follower needs one position with three valid coordinates."]
        if cls.uses_leader:
            L = c.vehicles.get(leader) if leader is not None else None
            if L is None:
                why.append("Pick a leader")
            elif not L.connected:
                why.append(f"Leader {L.name or L.sysid} has no link")
            elif L.lat is None or L.gps_fix < 3:
                why.append("Leader has no GPS position")
            elif self.run_of(leader):
                why.append("Leader is already in another formation")
            elif L.paused or L.mode in (RTL, LAND):
                why.append("Leader is paused, returning or landing")
        if not followers:
            why.append("Pick at least one follower")
        for s in followers:
            v = c.vehicles.get(s)
            n = f"Drone {s}" if not v or not v.name else v.name
            if v is None or not v.connected:
                why.append(f"{n}: no link")
                continue
            if v.flight_state != "Flying":
                why.append(f"{n}: not flying ({v.flight_state})")
            if v.gps_fix < 3:
                why.append(f"{n}: no GPS fix")
            if v.task and v.task_state in ("taking_off", "executing", "returning"):
                why.append(f"{n}: busy flying a plan")
            other = self.run_of(s)
            if other:
                why.append(f"{n}: already in {other.behavior.name}")
            if v.paused:
                why.append(f"{n}: paused (resume it first)")
            if v.mode in (RTL, LAND):
                why.append(f"{n}: in {v.mode_name}")
        if cls.uses_offsets:
            slots = [(0.0, 0.0, 0.0)] if cls.uses_leader else []
            slots += [tuple(offsets.get(s, (0, 0, 0))) for s in followers]
            for (i, a), (j, b) in itertools.combinations(enumerate(slots), 2):
                if math.dist(a, b) < MIN_SEPARATION_M:
                    who = lambda k: "the leader" if (cls.uses_leader and k == 0) else \
                        f"Drone {followers[k - (1 if cls.uses_leader else 0)]}"
                    why.append(f"{who(i)} and {who(j)} are less than {MIN_SEPARATION_M:.0f} m apart in the formation")
        return why

    def preview(self, kind, params, leader, followers, offsets) -> dict | None:
        """The flight into formation, planned from where the drones are. Call check() first."""
        beh = BEHAVIORS[kind](**params)
        offsets = {int(k): tuple(float(x) for x in v) for k, v in offsets.items()}
        return beh.preview(BehaviorRun(self, beh, leader, followers, offsets, run_id="preview"))

    # ------------------------------------------------------------ start / stop
    async def start(self, kind: str, params: dict, leader: int | None, followers: list[int],
                    offsets: dict[int, tuple]) -> dict:
        cls = BEHAVIORS[kind]
        followers = [int(s) for s in followers]
        offsets = {int(k): tuple(float(x) for x in v) for k, v in offsets.items()}
        problems = self.check(kind, leader, followers, offsets)
        if problems:
            return {"started": False, "problems": problems}
        beh = cls(**params)
        run = BehaviorRun(self, beh, leader if cls.uses_leader else None, followers, offsets)
        self.runs[run.id] = run
        for s in followers:
            v = self.core.vehicles[s]
            v.behavior, v.excluded = run.id, ""
        run.log(f"starting: leader {leader}, followers {followers}")
        if run.leader is not None:
            await self.core.set_rate(leader, 33, 10.0)     # leader position at 10 Hz, like Mission Planner
            run.leader_was_airborne = run.leader.airborne
            await self._set_speeds(run)
        try:
            r = beh.setup(run)
            if inspect.isawaitable(r):
                await r
        except Exception as e:
            await self._finish(run, "failed", f"setup failed: {e}")
            return {"started": False, "problems": [str(e)]}
        res = await asyncio.gather(*(self.core.set_mode(s, beh.follower_mode) for s in followers))
        for s, ok in zip(followers, res):
            if not ok:
                run.drop(s, f"would not enter {'GUIDED' if beh.follower_mode == GUIDED else 'FOLLOW'}")
        if run.state != "starting":
            return {"started": False, "problems": ["Formation stopped during setup."]}
        if not run.followers:
            await self._finish(run, "failed", "no follower accepted the mode change")
            return {"started": False, "problems": ["No follower accepted the mode change"]}
        run.state = "running"
        run.task = asyncio.create_task(self._loop(run))
        return {"started": True, "id": run.id, "dropped": run.dropped}

    async def stop(self, run_id: str, reason: str = "stopped by operator") -> dict:
        run = self.runs.get(run_id)
        if run is None or run.state in ("stopped", "failed"):
            return {}
        await self._finish(run, "stopped", reason)
        return {}

    async def forget(self, ids: set[int]):
        """These (simulated) drones are being removed: end their formations and drop every trace of them."""
        for r in [r for r in self.runs.values() if ids & {r.leader_id, *r.member_ids}]:
            try:
                await asyncio.wait_for(self.stop(r.id, "simulation ended"), 5)
            except asyncio.TimeoutError:
                pass                        # drones that already went silent cannot confirm
            self.runs.pop(r.id, None)
        # never write a simulated drone's speeds to a real one that gets the same number later
        saved = self._load_saved()
        if any(int(s) in ids for s in saved):
            self._write_saved({s: p for s, p in saved.items() if int(s) not in ids})

    async def _finish(self, run: BehaviorRun, state: str, reason: str, hold: bool = True):
        run.state, run.reason = state, reason
        if run.task and run.task is not asyncio.current_task():
            run.task.cancel()
        try:
            r = run.behavior.teardown(run)
            if inspect.isawaitable(r):
                await r
        except Exception as e:
            run.log(f"teardown failed: {e}", "error")
        ids = [s for s in run.member_ids if s not in run.dropped]
        for s in run.member_ids:
            v = self.core.vehicles.get(s)
            if v and v.behavior == run.id:
                v.behavior = None
        if hold:
            # followers that are still ours and flying: hover where they are in GUIDED. Not LOITER: LOITER
            # follows the throttle stick, so with the stick low (or no RC, as in SITL) they would descend and land.
            fly = [s for s in ids if (v := self.core.vehicles.get(s)) and v.airborne and v.mode in (GUIDED, FOLLOW)]

            async def hover(s):
                v = self.core.vehicles[s]
                if v.mode != GUIDED and not await self.core.set_mode(s, GUIDED, emergency=True):
                    return
                if v.lat is not None:
                    self.core.goto(s, v.lat, v.lon, v.alt)
            await asyncio.gather(*(hover(s) for s in fly))
        if run.leader_id is not None and run.leader_id in self.core.vehicles and \
                not any(r.leader_id == run.leader_id for r in self.active() if r is not run):
            asyncio.ensure_future(self.core.set_rate(run.leader_id, 33, 4.0))
        if run.changed:
            left = await self.restore_params(only=run.changed)
            if left:
                run.log("could not restore yet (will retry when connected): " + ", ".join(left), "warn")
        run.log(f"{state}: {reason}" + (" — followers hovering in place (GUIDED)" if hold else ""),
                "info" if state == "stopped" else "warn")

    # ------------------------------------------------------------ speeds
    # Formations hold together best at walking-to-jogging speed (2–5 m/s in field tests), and a follower
    # can only regain its slot if it may fly faster than the leader. ArduCopter resets GUIDED/FOLLOW speed
    # to WPNAV_SPEED whenever its controller restarts, so the parameters themselves are changed (and
    # saved to disk so they're put back even if swarmctl is closed mid-flight).
    def _saved_path(self):
        return self.core.data_dir / "params_to_restore.json"

    def _load_saved(self) -> dict:
        try:
            return json.loads(self._saved_path().read_text())
        except Exception:
            return {}

    def _write_saved(self, d: dict):
        p = self._saved_path()
        if d:
            p.write_text(json.dumps(d, indent=1))
        elif p.exists():
            p.unlink()

    async def _set_tracked(self, run, sysid: int, name: str, value: float) -> bool:
        c = self.core
        old = await c.param_get(sysid, name)
        if old is None:
            run.log(f"could not read {name}", "warn", sysid)
            return False
        saved = self._load_saved()
        saved.setdefault(str(sysid), {}).setdefault(name, old)     # keep the oldest (true) original
        self._write_saved(saved)
        run.changed.append((sysid, name))
        return await c.param_set(sysid, name, value)

    async def _set_speeds(self, run: BehaviorRun):
        beh, c = run.behavior, self.core
        cap = float(getattr(beh, "leader_speed", 0) or 0)
        margin = float(getattr(beh, "catch_up", 3.0) or 3.0)
        L = run.leader_id
        if L is None:
            return
        if cap > 0:
            ok = await self._set_tracked(run, L, "LOIT_SPEED", cap * 100)
            ok = await self._set_tracked(run, L, "WPNAV_SPEED", cap * 100) and ok
            run.log(f"leader speed capped at {cap:g} m/s" if ok else "leader speed cap not confirmed",
                    "info" if ok else "warn")
            lead = cap
        else:
            vals = [await c.param_get(L, n) for n in ("LOIT_SPEED", "WPNAV_SPEED")]
            lead = max([v / 100 for v in vals if v] or [12.5])
        fs = lead + margin
        res = [await self._set_tracked(run, f, "WPNAV_SPEED", fs * 100) for f in run.member_ids]
        run.log(f"followers may fly up to {fs:g} m/s" + ("" if all(res) else " (not confirmed on all)"),
                "info" if all(res) else "warn")

    async def restore_params(self, only: list[tuple[int, str]] | None = None) -> list[str]:
        """Put back speed parameters changed by behaviors. Returns what is still pending."""
        saved = self._load_saved()
        left = []
        for sk, params in list(saved.items()):
            s = int(sk)
            v = self.core.vehicles.get(s)
            for name, val in list(params.items()):
                if only is not None and (s, name) not in only:
                    continue
                if any(s == r.leader_id or s in r.member_ids for r in self.active()) and only is None:
                    continue          # still in use by a running behavior
                if v is not None and v.connected and await self.core.param_set(s, name, val):
                    del params[name]
                    self.core.event("info", f"{name} restored to {val:g}", s)
                else:
                    left.append(f"Drone {s} {name}={val:g}")
            if not params:
                del saved[sk]
        self._write_saved(saved)
        return left

    async def _restore_loop(self):
        """Parameters left changed by a crash or a lost link: restore when the drone is back."""
        while True:
            await asyncio.sleep(5)
            if self._load_saved():
                await self.restore_params()

    def start_background(self):
        if self._load_saved():
            self.core.event("warn", "Speed parameters from an earlier formation were not restored yet: "
                                    "they will be put back as each drone connects")
        self.core._tasks.append(asyncio.create_task(self._restore_loop()))

    # ------------------------------------------------------------ loop
    async def _loop(self, run: BehaviorRun):
        period = 1.0 / max(1.0, run.behavior.rate_hz)
        last = time.monotonic()
        try:
            while run.state in ("running", "holding"):
                await asyncio.sleep(period)
                now = time.monotonic()
                dt = now - last
                last = now
                # followers the pilot or a failsafe took over
                for s in list(run.member_ids):
                    v = self.core.vehicles.get(s)
                    if s in run.dropped or v is None:
                        continue
                    if v.excluded:
                        run.drop(s, v.excluded)
                    elif not v.paused and v.mode in (RTL, LAND):
                        run.drop(s, f"in {v.mode_name}")
                    elif v.flight_state == "Grounded":
                        run.drop(s, "landed / disarmed")
                if not [s for s in run.member_ids if s not in run.dropped]:
                    await self._finish(run, "stopped", "no followers left", hold=False)
                    return
                if run.leader_id is not None and not await self._leader_ok(run):
                    continue
                if not run.followers:     # all paused or out of contact
                    continue
                run.time += dt
                try:
                    run.behavior.tick(run, dt)
                except Exception as e:
                    run.log(f"tick failed: {e}", "error")
                    await self._finish(run, "failed", f"behavior error: {e}")
                    return
        except asyncio.CancelledError:
            pass

    async def _leader_ok(self, run: BehaviorRun) -> bool:
        L = run.leader
        now = time.monotonic()
        if L is not None and L.airborne:
            run.leader_was_airborne = True
        if L is not None and run.leader_was_airborne and L.flight_state == "Grounded":
            await self._finish(run, "stopped", "leader landed")
            return False
        fresh = L is not None and L.connected and L.lat is not None and now - L.pos_time < LEADER_STALE_S
        if fresh:
            if run.state == "holding":
                run.log("leader position back: following again")
            run.state, run.leader_lost_since = "running", None
            return True
        if run.leader_lost_since is None:
            run.leader_lost_since = now
            run.state = "holding"
            run.log("leader position lost: followers holding", "warn")
            try:
                run.behavior.on_leader_lost(run)
            except Exception as e:
                run.log(f"on_leader_lost failed: {e}", "error")
            for f in run.followers:
                run.hold(f)
        elif now - run.leader_lost_since > LEADER_LOST_S:
            await self._finish(run, "stopped", f"leader lost for {LEADER_LOST_S:.0f} s")
        return False

    # ------------------------------------------------------------ pause hooks
    def _on_pause(self, ids):
        for r in self.active():
            hit = [s for s in ids if s in r.member_ids]
            if hit:
                try:
                    r.behavior.on_pause(r, hit)
                except Exception as e:
                    r.log(f"on_pause failed: {e}", "error")

    def _on_resume(self, ids):
        for r in self.active():
            hit = [s for s in ids if s in r.member_ids]
            if hit:
                try:
                    r.behavior.on_resume(r, hit)
                except Exception as e:
                    r.log(f"on_resume failed: {e}", "error")


def _load_builtin():
    from . import formation, follow  # noqa: F401  (they register themselves)


_load_builtin()
