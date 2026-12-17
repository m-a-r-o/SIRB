"""Hands-on flight commands for any group of drones: take off, set mode,
fly to a point, disarm on the ground. These are Mission Planner's swarm
buttons, made safer:

  * Take off does GUIDED → arm → climb in one go, drone by drone a moment
    apart, and checks every step (Mission Planner fires them all blindly).
  * Paused drones, drones flying a plan or a formation, and drones the pilot
    has taken over are skipped, with the reason shown.
  * Fly here moves a group together, keeping each drone's place in the group.
"""
from __future__ import annotations

import asyncio
import itertools
import math

from .behaviors import MIN_SEPARATION_M
from .behaviors.formation import Formation
import time

from .geo import LocalFrame, distance_m
from .vehicle import AUTO, GUIDED, LAND, LOITER, MODE_IDS, MODES, RTL

MAX_TAKEOFF_ALT = 120.0


class Flight:
    def __init__(self, core, behaviors):
        self.core, self.behaviors = core, behaviors
        self.moves: dict[int, dict] = {}     # sysid -> relocation in progress (for the map)
        self.taking_off: dict[int, asyncio.Task] = {}
        self.fence_of = None                 # sysid -> fence uploaded to it (TaskEngine.fence_of)

    def _busy(self, v) -> str:
        if v.paused:
            return "paused"
        if v.task and not v.excluded and v.task_state in ("taking_off", "executing", "returning", "uploaded", "waiting to take off"):
            return "assigned to a plan"
        r = self.behaviors.run_of(v.sysid)
        if r and v.sysid != r.leader_id:
            return f"following in {r.behavior.name}"
        return ""

    def takeoff_problem(self, v):
        return (self._busy(v) or v.launch_problem())

    def cancel_takeoffs(self, ids):
        for sysid in ids:
            job = self.taking_off.get(sysid)
            if job and not job.done():
                job.cancel()

    async def takeoff(self, scope, alt: float, stagger: float = 1.0) -> dict:
        alt = float(alt)
        if not 2 <= alt <= MAX_TAKEOFF_ALT:
            raise ValueError(f"Take-off altitude must be 2–{MAX_TAKEOFF_ALT:.0f} m")
        ids = sorted(set(self.core.scope_ids(scope)))
        skipped, go = {}, []
        for s in ids:
            v = self.core.vehicles[s]
            why = "takeoff pending" if s in self.taking_off else self.takeoff_problem(v)
            if why:
                skipped[s] = why
            else:
                go.append(s)

        async def one(i, s, v):
            await asyncio.sleep(i * stagger)
            def blocked():
                return "vehicle changed" if self.core.vehicles.get(s) is not v else self.takeoff_problem(v)
            if reason := blocked():
                return s, reason
            if not await self.core.set_mode(s, GUIDED):
                return s, "would not enter GUIDED"
            # the EKF can still be settling just after pre-arm reports OK: keep trying for up to 20 s
            for _ in range(10):
                if reason := blocked():
                    return s, reason
                if await self.core.arm(s, True):
                    break
                await asyncio.sleep(2.0)
            else:
                return s, "arming refused: " + (v.texts[-1][2] if v.texts else "check pre-arm messages")
            if reason := blocked():
                return s, "Check armed state immediately. Takeoff cancelled. " + reason
            if v.mode != GUIDED:
                return s, "mode changed. Check armed state"
            if not await self.core.takeoff(s, alt):
                return s, "takeoff unconfirmed. Check flight and armed state immediately"
            for _ in range(60):          # 6 s to get off the ground
                if v.flight_state == "Flying" and not v.position_problem():
                    return s, "ok"
                await asyncio.sleep(0.1)
            return s, "climb unconfirmed. Check armed state and altitude"

        jobs = {s: asyncio.create_task(one(i, s, self.core.vehicles[s])) for i, s in enumerate(go)}
        self.taking_off.update(jobs)
        try:
            outcomes = await asyncio.gather(*jobs.values(), return_exceptions=True)
            res = {}
            for sysid, outcome in zip(go, outcomes):
                if isinstance(outcome, asyncio.CancelledError):
                    res[sysid] = "takeoff interrupted. Verify armed state"
                elif isinstance(outcome, Exception):
                    res[sysid] = f"takeoff unconfirmed. Check aircraft. {outcome}"
                else:
                    res[sysid] = outcome[1]
        finally:
            for sysid in jobs:
                self.taking_off.pop(sysid, None)
        ok = [s for s, r in res.items() if r == "ok"]
        self.core.event("info", f"TAKE OFF to {alt:g} m: {len(ok)}/{len(go)} climbing" +
                        (f", {len(skipped)} skipped" if skipped else ""))
        for s, r in res.items():
            if r != "ok":
                self.core.event("warn", f"Take-off: {r}", s)
        return {"result": res, "skipped": skipped}

    def set_altitudes(self, targets, run_id=None, revision=None):
        """Above-home metres for independent holds, leader-relative metres for live slots."""
        if not targets or any(type(z) not in (int, float) or not math.isfinite(z) for z in targets.values()):
            raise ValueError("Enter a valid height for each selected drone")
        run = None
        if run_id is not None:
            run = self.behaviors.runs.get(run_id)
            if not run or run.state != "running" or not isinstance(run.behavior, Formation):
                raise ValueError("Live slot edits require a running ground-driven formation")
            if revision != run.altitude_revision or not set(targets).issubset(run.member_ids) or run.dropped:
                raise ValueError("Formation changed. Reopen Altitude to review members and offsets.")
            targets = {s: targets.get(s, run.offsets[s][2]) for s in run.member_ids}
        ids = [run.leader_id, *targets] if run else list(targets)
        vehicles = self.core.vehicles
        paths = {}
        for s in ids:
            v = vehicles.get(s)
            if not v or v.position_problem() or v.paused or not v.armed or v.flight_state != "Flying" or v.excluded:
                raise ValueError(f"Check #{s} link, position, armed state and pause status")
            if self.behaviors.run_of(s) is not run or s in self.taking_off:
                raise ValueError(f"#{s} changed flight state. Review recipients.")
            if v.mode != GUIDED and not (run and s == run.leader_id and v.mode not in (RTL, LAND)):
                raise ValueError(f"#{s} must be in GUIDED")
            if run:
                if s == run.leader_id:
                    paths[s] = (v.amsl, v.amsl)
                    continue
                height = vehicles[run.leader_id].alt + targets[s]
                floor = run.behavior.min_alt
            else:
                if self._busy(v) or s in self.moves or math.hypot(v.vx, v.vy) > 0.5 or abs(v.vz) > 0.5:
                    raise ValueError(f"Wait for #{s} to hover in GUIDED, clear of active missions")
                fence = self.fence_of(s) if self.fence_of else None
                if fence and _outside_fence(fence, v.lat, v.lon):
                    raise ValueError(f"#{s} is outside its fence")
                height, floor = targets[s], 2
            if not floor <= height <= MAX_TAKEOFF_ALT:
                raise ValueError(f"#{s} target must be {floor:g} to {MAX_TAKEOFF_ALT:g} m above home")
            paths[s] = tuple(sorted((v.amsl, v.amsl + height - v.alt)))

        # Reject overlapping vertical travel bands for nearby current positions or slots.
        others = [s for s, v in vehicles.items() if s not in paths and v.airborne and not v.position_problem()]
        for a, b in itertools.chain(itertools.combinations(ids, 2), itertools.product(ids, others)):
            va, vb = vehicles[a], vehicles[b]
            gap = distance_m(va.lat, va.lon, vb.lat, vb.lon)
            if run and b in paths:
                gap = min(gap, math.dist(run.offsets.get(a, (0, 0))[:2], run.offsets.get(b, (0, 0))[:2]))
            lo, hi = paths[a]
            low, high = paths.get(b, (vb.amsl, vb.amsl))
            if math.hypot(gap, max(0, lo - high, low - hi)) < MIN_SEPARATION_M:
                raise ValueError(f"#{a} and #{b} could pass within {MIN_SEPARATION_M:g} m. Separate horizontally first.")
        if run:
            run.offsets.update({s: (*run.offsets[s][:2], z) for s, z in targets.items()})
            run.altitude_revision += 1
            message = "Formation heights updated. Monitor the profile."
        else:
            failed = [s for s, z in targets.items() if not self.core.goto(s, vehicles[s].lat, vehicles[s].lon, z)]
            message = ("No route for " + ", ".join(f"#{s}" for s in failed) if failed else
                       "Height targets sent. Verify actual altitudes.")
        self.core.event("info", message)
        return {"message": message}

    async def set_mode(self, scope, mode: str) -> dict:
        m = MODE_IDS.get(mode)
        if m is None:
            raise ValueError(f"Unknown mode {mode}")
        ids, skipped = [], {}
        for s in self.core.scope_ids(scope):
            v = self.core.vehicles[s]
            why = self._busy(v) or ("no link" if not v.connected else "")
            if why:
                skipped[s] = why
            else:
                ids.append(s)
        res = dict(zip(ids, await asyncio.gather(*(self.core.set_mode(s, m) for s in ids))))
        self.core.event("info", f"MODE {mode}: {sum(res.values())}/{len(ids)} confirmed" +
                        (f", {len(skipped)} skipped" if skipped else ""))
        return {"result": res, "skipped": skipped}

    async def disarm(self, scope) -> dict:
        ids = [s for s in self.core.scope_ids(scope) if self.core.vehicles[s].armed]
        flying = [s for s in ids if not self.core.vehicles[s].grounded]
        ids = [s for s in ids if s not in flying]
        res = dict(zip(ids, await asyncio.gather(*(self.core.arm(s, False) for s in ids))))
        self.core.event("info", f"DISARM: {sum(res.values())}/{len(ids)} disarmed" +
                        (f", {len(flying)} without confirmed ground state were left alone" if flying else ""))
        return {"result": res, "flying": flying}

    async def fly_to(self, scope, lat: float, lon: float, alt: float | None = None) -> dict:
        """Fly a group to a point in GUIDED, keeping their spacing (the group centre goes to the point)."""
        ids, skipped = [], {}
        for s in self.core.scope_ids(scope):
            v = self.core.vehicles[s]
            why = v.position_problem() or ("flight not confirmed" if v.flight_state != "Flying" else "") or self._busy(v)
            if why:
                skipped[s] = why
            else:
                ids.append(s)
        if not ids:
            return {"result": {}, "skipped": skipped}
        vs = [self.core.vehicles[s] for s in ids]
        f = LocalFrame(sum(v.lat for v in vs) / len(vs), sum(v.lon for v in vs) / len(vs))
        tx, ty = f.to_xy(lat, lon)

        async def one(v):
            if v.mode != GUIDED:
                if not await self.core.set_mode(v.sysid, GUIDED):
                    return v.sysid, False
            x, y = f.to_xy(v.lat, v.lon)
            dlat, dlon = f.to_ll(tx + x, ty + y)
            self.core.goto(v.sysid, dlat, dlon, alt if alt is not None else max(v.alt, 2.0))
            return v.sysid, True

        res = dict(await asyncio.gather(*(one(v) for v in vs)))
        self.core.event("info", f"FLY HERE: {sum(res.values())}/{len(ids)} on their way" +
                        (f", {len(skipped)} skipped" if skipped else ""))
        return {"result": res, "skipped": skipped}

    # ------------------------------------------------------------------ relocate (drag on the map)
    async def relocate(self, sysid: int, lat: float, lon: float, alt: float | None = None) -> dict:
        """Move one flying drone to a point. A drone holding in LOITER (or paused) flies there in
        GUIDED and goes back to LOITER on arrival; a drone already in GUIDED just gets a new target."""
        c = self.core
        v = c.vehicles.get(sysid)
        if v is None or not v.connected:
            raise ValueError("Drone has no link")
        if v.grounded:
            raise ValueError(f"Drone {sysid} is on the ground")
        if v.flight_state != "Flying":
            raise ValueError(f"Flight not confirmed for drone {sysid} ({v.flight_state})")
        if problem := v.position_problem():
            raise ValueError(problem)
        if v.mode == AUTO:
            raise ValueError("Drone is flying its mission: Pause it first, then drag it")
        if v.mode_name not in ("LOITER", "GUIDED", "BRAKE", "POSHOLD", "RTL"):
            raise ValueError(f"Drone is in {v.mode_name}: it can be moved from LOITER, GUIDED, BRAKE, POSHOLD or RTL")
        r = self.behaviors.run_of(sysid)
        if r and sysid != r.leader_id:
            raise ValueError(f"Drone is following in {r.behavior.name}: move the leader instead")
        dist = distance_m(v.lat, v.lon, lat, lon)
        if dist > 2000:
            raise ValueError(f"That is {dist / 1000:.1f} km away: relocations are limited to 2 km")
        alt = float(alt) if alt not in (None, "") else max(v.alt, 2.0)
        if not 2 <= alt <= 120:
            raise ValueError("Altitude must be 2–120 m")
        fence = self.fence_of(sysid) if self.fence_of else None
        if fence and _outside_fence(fence, lat, lon):
            raise ValueError("That point is outside this drone's fence, and ArduPilot refuses targets there. "
                             "Drop it inside the fence (turn on Fences on the map to see it).")
        # mode to return to on arrival: the mode it was holding in (after an RTL it holds in LOITER)
        back = None if v.mode == GUIDED else (LOITER if v.mode == RTL else v.mode)
        if back is not None and not await c.set_mode(sysid, GUIDED):
            raise ValueError("Drone would not enter GUIDED")
        c.goto(sysid, lat, lon, alt)
        mv = {"lat": lat, "lon": lon, "alt": alt, "back": MODES.get(back) if back is not None else None,
              "started": time.monotonic(), "id": object()}
        self.moves[sysid] = mv
        c.event("info", f"Moving {dist:.0f} m to the dragged point at {alt:g} m" +
                (f", then back to {MODES.get(back)}" if back is not None else ""), sysid)
        asyncio.ensure_future(self._watch_move(sysid, mv, back))
        return {"distance_m": round(dist), "back_to": mv["back"]}

    async def _watch_move(self, sysid, mv, back):
        c = self.core
        v = c.vehicles[sysid]
        deadline = time.monotonic() + 300
        while time.monotonic() < deadline:
            await asyncio.sleep(0.5)
            if self.moves.get(sysid) is not mv:          # replaced by a newer drag
                return
            if v.mode != GUIDED or not v.armed:          # pilot, failsafe, pause or RTL took over
                break
            if v.lat is not None and distance_m(v.lat, v.lon, mv["lat"], mv["lon"]) < 1.5 and \
                    abs(v.alt - mv["alt"]) < 1.0 and v.groundspeed < 0.6:
                if back is not None:
                    await c.set_mode(sysid, back)
                c.event("info", "Arrived" + (f", holding in {MODES.get(back)}" if back is not None else ""), sysid)
                break
        if self.moves.get(sysid) is mv:
            del self.moves[sysid]

    def moves_status(self) -> dict:
        return {str(s): {k: m[k] for k in ("lat", "lon", "alt", "back")} for s, m in self.moves.items()}


def _outside_fence(fence: dict, lat: float, lon: float) -> bool:
    from shapely.geometry import Point, Polygon
    p = Point(lon, lat)
    inc = fence.get("inclusion") or []
    if len(inc) >= 3 and not Polygon([(q[1], q[0]) for q in inc]).contains(p):
        return True
    return any(len(ex) >= 3 and Polygon([(q[1], q[0]) for q in ex]).contains(p) for ex in fence.get("exclusions", []))


__all__ = ["Flight", "MODES"]
