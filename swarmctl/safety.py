"""Safety supervisor: Pause/Resume, RTL, Land, Kill, and watching for the pilot
or a failsafe taking a drone over.

Rules:
  * Emergency commands go out on every link a drone is on and skip the
    fan-out limit.
  * Pause puts drones in LOITER (BRAKE without a good GPS fix) and remembers
    the mode each was in. Resume puts each ready drone back in that mode.
  * If a drone's mode changes and swarmctl did not command it (RC switch,
    battery or fence failsafe), the drone is excluded from its task and Resume
    never overrides it.
"""
from __future__ import annotations

import asyncio

from .vehicle import BRAKE, HOLD_MODES, LAND, LOITER, MODES, RTL

RESUME_MIN_BATTERY = 30


class Safety:
    def __init__(self, core):
        self.core = core
        core.mode_listeners.append(self._on_mode_change)
        self.hooks_pause: list = []     # callables(sysids) for task engine / behaviors
        self.hooks_resume: list = []
        self.before_resume: list = []   # async callables(vehicle): may return an async callable to run once resumed
        self.hooks_recall: list = []    # callables(sysids) when drones are sent home or told to land

    # --------------------------------------------------------------- watching
    def _on_mode_change(self, v, old, new, external):
        if not external:
            return
        if v.paused or v.task or v.behavior:
            if not v.excluded:
                v.excluded = f"{MODES.get(new, new)} by pilot or failsafe"
                hint = (" (failsafe or fence). It is yours now: select it and pick a mode, or drag it on the map"
                        if new in (RTL, LAND) else " (pilot or failsafe). It is yours now")
                self.core.event("warn", f"Left its task: mode changed to {MODES.get(new, new)} outside swarmctl{hint}", v.sysid)
            v.paused = False

    # --------------------------------------------------------------- pause
    async def pause(self, scope) -> dict:
        ids = self.core.scope_ids(scope)
        targets = []
        for s in ids:
            v = self.core.vehicles[s]
            if v.excluded or v.paused:
                continue
            v.paused = True
            v.paused_from = v.mode
            if (v.airborne or v.armed) and v.mode not in (RTL, LAND):
                targets.append(v)
        for h in self.hooks_pause:
            h(ids)

        async def hold(v):
            mode = LOITER if v.gps_fix >= 3 else BRAKE
            if v.mode in HOLD_MODES:
                return v.sysid, True
            ok = await self.core.set_mode(v.sysid, mode, emergency=True)
            if not ok and mode == LOITER:
                ok = await self.core.set_mode(v.sysid, BRAKE, emergency=True)
            return v.sysid, ok

        res = dict(await asyncio.gather(*(hold(v) for v in targets)))
        n_ok = sum(res.values())
        tset = {v.sysid for v in targets}
        ground = [s for s in ids if s not in tset and self.core.vehicles[s].paused]
        self.core.event("warn", f"PAUSE: {n_ok}/{len(targets)} airborne drones holding" +
                        (f", {len(ground)} held on the ground" if ground else ""))
        return {"paused": ids, "holding": res}

    def readiness(self, sysid: int) -> list[str]:
        """Reasons a paused drone can't resume (empty list = ready)."""
        v = self.core.vehicles[sysid]
        why = []
        if v.excluded:
            why.append(v.excluded)
        if not v.connected:
            why.append("no link")
        if not (v.grounded or v.airborne):
            why.append("flight state unknown")
        if v.gps_fix < 3:
            why.append("GPS fix lost")
        if v.battery_pct is not None and v.battery_pct < RESUME_MIN_BATTERY and v.airborne:
            why.append(f"battery {v.battery_pct}%")
        if v.airborne and v.mode not in HOLD_MODES:
            why.append(f"in {v.mode_name}, not holding")
        return why

    def resume_report(self, scope) -> list[dict]:
        out = []
        for s in self.core.scope_ids(scope):
            v = self.core.vehicles[s]
            if v.paused or v.excluded:
                out.append({"sysid": s, "name": v.name or f"Drone {s}", "ready": not self.readiness(s),
                            "problems": self.readiness(s),
                            "resume_to": MODES.get(v.paused_from, "?") if v.airborne else "ground"})
        return out

    async def resume(self, scope, only_ready: bool = True) -> dict:
        report = self.resume_report(scope)
        if not only_ready and any(not r["ready"] for r in report):
            return {"resumed": [], "report": report, "refused": "Some drones are not ready"}
        go = [r["sysid"] for r in report if r["ready"]]

        async def back(s):
            v = self.core.vehicles[s]
            mode = v.paused_from if v.paused_from not in (None, *HOLD_MODES) else None
            if not v.airborne or mode is None:
                v.paused = False
                return s, True
            after = [await h(v) for h in self.before_resume]
            if v.excluded or not v.paused:        # taken over, or sent home, in the meantime
                return s, False
            v.paused = False
            ok = await self.core.set_mode(s, mode, emergency=True)
            for h in after:
                if ok and h:
                    await h()
            return s, ok

        res = dict(await asyncio.gather(*(back(s) for s in go)))
        for h in self.hooks_resume:
            h(go)
        left = [r["sysid"] for r in report if not r["ready"]]
        self.core.event("info", f"RESUME: {sum(res.values())} drones resumed" + (f", {len(left)} left holding" if left else ""))
        return {"resumed": go, "result": res, "report": report}

    # --------------------------------------------------------------- recall
    async def _all(self, scope, mode, label):
        ids = [s for s in self.core.scope_ids(scope) if self.core.vehicles[s].armed]
        for s in ids:
            v = self.core.vehicles[s]
            v.paused = False
            if v.task and v.task_state not in ("landed",):
                v.task_state = "returning" if mode == RTL else "landing"
        res = dict(zip(ids, await asyncio.gather(*(self.core.set_mode(s, mode, emergency=True) for s in ids))))
        for h in self.hooks_recall:
            h(ids)
        self.core.event("warn", f"{label}: {sum(res.values())}/{len(ids)} drones confirmed")
        return {"result": res}

    async def rtl(self, scope):
        return await self._all(scope, RTL, "RTL")

    async def land(self, scope):
        return await self._all(scope, LAND, "LAND")

    async def kill(self, sysid: int):
        ok = await self.core.arm(sysid, False, force=True, emergency=True)
        self.core.event("error", "KILL: motors force-disarmed" if ok else "KILL: no confirmation", sysid)
        return {"ok": ok}
