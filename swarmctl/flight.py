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

from .geo import LocalFrame
from .vehicle import GUIDED, MODE_IDS, MODES

MAX_TAKEOFF_ALT = 120.0


class Flight:
    def __init__(self, core, behaviors):
        self.core, self.behaviors = core, behaviors

    def _busy(self, v) -> str:
        if v.paused:
            return "paused"
        if v.task and v.task_state in ("taking_off", "executing", "returning", "uploaded"):
            return "assigned to a plan"
        r = self.behaviors.run_of(v.sysid)
        if r and v.sysid != r.leader_id:
            return f"following in {r.behavior.name}"
        return ""

    async def takeoff(self, scope, alt: float, stagger: float = 1.0) -> dict:
        alt = float(alt)
        if not 2 <= alt <= MAX_TAKEOFF_ALT:
            raise ValueError(f"Take-off altitude must be 2–{MAX_TAKEOFF_ALT:.0f} m")
        ids = self.core.scope_ids(scope)
        skipped, go = {}, []
        for s in ids:
            v = self.core.vehicles[s]
            why = self._busy(v) or ("no link" if not v.connected else "") or \
                ("already flying" if v.airborne else "") or ("no GPS fix" if v.gps_fix < 3 else "") or \
                ("pre-arm checks failing" if v.prearm_ok is False else "")
            if why:
                skipped[s] = why
            else:
                go.append(s)

        async def one(i, s):
            await asyncio.sleep(i * stagger)
            v = self.core.vehicles[s]
            if not await self.core.set_mode(s, GUIDED):
                return s, "would not enter GUIDED"
            # the EKF can still be settling just after pre-arm reports OK: keep trying for up to 20 s
            for _ in range(10):
                if await self.core.arm(s, True):
                    break
                await asyncio.sleep(2.0)
            else:
                return s, "arming refused: " + (v.texts[-1][2] if v.texts else "check pre-arm messages")
            if not await self.core.takeoff(s, alt):
                await self.core.arm(s, False)
                return s, "take-off refused (disarmed again)"
            for _ in range(60):          # 6 s to get off the ground
                if v.alt > 0.5:
                    return s, "ok"
                await asyncio.sleep(0.1)
            return s, "armed but not climbing"

        res = dict(await asyncio.gather(*(one(i, s) for i, s in enumerate(go))))
        ok = [s for s, r in res.items() if r == "ok"]
        self.core.event("info", f"TAKE OFF to {alt:g} m: {len(ok)}/{len(go)} climbing" +
                        (f", {len(skipped)} skipped" if skipped else ""))
        for s, r in res.items():
            if r != "ok":
                self.core.event("warn", f"Take-off: {r}", s)
        return {"result": res, "skipped": skipped}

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
        flying = [s for s in ids if self.core.vehicles[s].airborne]
        ids = [s for s in ids if s not in flying]
        res = dict(zip(ids, await asyncio.gather(*(self.core.arm(s, False) for s in ids))))
        self.core.event("info", f"DISARM: {sum(res.values())}/{len(ids)} disarmed" +
                        (f", {len(flying)} still flying were left alone (use Land or Kill)" if flying else ""))
        return {"result": res, "flying": flying}

    async def fly_to(self, scope, lat: float, lon: float, alt: float | None = None) -> dict:
        """Fly a group to a point in GUIDED, keeping their spacing (the group centre goes to the point)."""
        ids, skipped = [], {}
        for s in self.core.scope_ids(scope):
            v = self.core.vehicles[s]
            r = self.behaviors.run_of(s)
            why = ("not flying" if not v.airborne else "") or self._busy(v) or \
                ("no link" if not v.connected else "") or ("no position" if v.lat is None else "")
            if r and s == r.leader_id:
                why = ""                     # moving the leader is how a formation is flown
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


__all__ = ["Flight", "MODES"]
