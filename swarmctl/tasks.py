"""Plan layers and the task engine that flies them.

A layer is one plan on the map: either an *area split* (one area divided
between several drones) or an *individual* plan (one drone, its own area,
mission type and settings). Layers stay on the map until deleted, so a fleet
can fly several different plans at once.
"""
from __future__ import annotations

import asyncio
import json
from shapely.geometry import Polygon

from . import planner as P
from .geo import distance_m
from .missions import REGISTRY
from .vehicle import AUTO, GUIDED, LAND, RTL

FENCE_PARAMS = {"FENCE_TYPE": 4, "FENCE_ACTION": 1, "FENCE_ENABLE": 1}   # polygon fence, RTL/land on breach
ACTIVE = ("preview", "uploaded", "running")


MAX_REACH_M = 10_000  # refuse plans whose area is further than this from a drone's home


class PlanConflict(Exception):
    def __init__(self, msg, layers):
        super().__init__(msg)
        self.layers = layers


def _layer_from_dict(d: dict) -> P.Layer:
    L = P.Layer(id=d["id"], name=d["name"], kind=d["kind"], mission_type=d["mission_type"], params=d["params"],
                area=[tuple(p) for p in d["area"]], nofly=[[tuple(p) for p in nf] for nf in d["nofly"]],
                drones=d["drones"], heading=d["heading"], visible=d.get("visible", True), status=d.get("status", "preview"))
    L.cells = {int(k): v for k, v in d["cells"].items()}
    L.missions = {int(k): [P.MissionItem(**i) for i in v] for k, v in d["missions"].items()}
    L.fences = {int(k): v for k, v in d["fences"].items()}
    L.stats = {int(k): v for k, v in d["stats"].items()}
    L.warnings = d.get("warnings", [])
    return L


def mission_tuples(items: list[P.MissionItem], home) -> list[tuple]:
    out = [(0, P.NAV_WAYPOINT, 0, 0, 0, 0, int(home[0] * 1e7), int(home[1] * 1e7), 0.0)]  # seq 0 = home
    for i in items:
        out.append((i.frame, i.command, i.p1, i.p2, i.p3, i.p4, int(i.lat * 1e7), int(i.lon * 1e7), float(i.alt)))
    return out


def fence_tuples(fence: dict) -> list[tuple]:
    out = []
    poly = fence["inclusion"]
    for lat, lon in poly:
        out.append((0, P.FENCE_INCLUSION, len(poly), 0, 0, 0, int(lat * 1e7), int(lon * 1e7), 0.0))
    for ex in fence["exclusions"]:
        for lat, lon in ex:
            out.append((0, P.FENCE_EXCLUSION, len(ex), 0, 0, 0, int(lat * 1e7), int(lon * 1e7), 0.0))
    return out


def _same(a: tuple, b: tuple) -> bool:
    if a[1] != b[1]:
        return False
    if a[1] in (P.NAV_WAYPOINT, P.NAV_LAND, P.FENCE_INCLUSION, P.FENCE_EXCLUSION):
        return abs(a[6] - b[6]) <= 1 and abs(a[7] - b[7]) <= 1 and abs(a[8] - b[8]) < 0.05
    return True


class TaskEngine:
    def __init__(self, core, safety, transit_base: float = 50.0, transit_step: float = 5.0, transit_levels: int = 8):
        self.core = core
        self.safety = safety
        self.transit_base, self.transit_step, self.transit_levels = transit_base, transit_step, transit_levels
        self.layers: dict[str, P.Layer] = {}
        self.uploaded_fences: dict[int, dict] = {}     # sysid -> fence last uploaded to it
        self.version = 0
        for d in core._load_json("plans.json", []):
            try:
                L = _layer_from_dict(d)
                if L.status == "running":
                    L.status = "uploaded"
                self.layers[L.id] = L
            except Exception as e:  # stale file from an older version
                core.event("warn", f"Skipped a saved plan: {e}")
        self._launchers: dict[int, asyncio.Task] = {}

    async def start(self):
        self.core._tasks.append(asyncio.create_task(self._loop()))

    # ------------------------------------------------------------- storage
    def _changed(self):
        self.version += 1
        (self.core.data_dir / "plans.json").write_text(json.dumps([L.to_dict() for L in self.layers.values()]))

    def layer_list(self):
        return [L.to_dict() for L in self.layers.values()]

    def transit_alt(self, sysid: int) -> float:
        ranks = sorted(self.core.vehicles)
        k = ranks.index(sysid) if sysid in ranks else sysid
        return self.transit_base + (k % self.transit_levels) * self.transit_step

    # ------------------------------------------------------------- planning
    def plan(self, *, kind: str, mission_type: str, params: dict, area, nofly, drones: list[int],
             name: str = "", replace: bool = False) -> P.Layer:
        if mission_type not in REGISTRY:
            raise ValueError(f"Unknown mission type {mission_type}")
        mission = REGISTRY[mission_type](**params)
        centre = list(Polygon(area).centroid.coords)[0] if len(area) >= 3 else (0.0, 0.0)
        infos = []
        for s in drones:
            v = self.core.vehicles.get(int(s))
            if v is None:
                raise ValueError(f"Drone {s} is not connected")
            home = v.home or ((v.lat, v.lon) if v.lat is not None else None)
            if home is None:
                raise ValueError(f"Drone {s} has no position yet")
            far = distance_m(home[0], home[1], centre[0], centre[1])
            if far > MAX_REACH_M:
                raise ValueError(f"The area is {far / 1000:.1f} km from {v.name}'s home "
                                 f"(limit {MAX_REACH_M / 1000:.0f} km). Draw it near the drones.")
            infos.append(P.DroneInfo(int(s), home, weight=float(v.profile.get("endurance_min") or 1.0),
                                     transit_alt=self.transit_alt(int(s)), profile=v.profile))

        clash = [L for L in self.layers.values() if L.status in ACTIVE and set(L.drones) & {d.sysid for d in infos}]
        if clash:
            busy = [L for L in clash if L.status != "preview"]
            if busy:
                raise ValueError(f"Drone(s) already flying or uploaded in '{busy[0].name}'")
            if not replace:
                raise PlanConflict("Some of these drones are already in another plan", [L.id for L in clash])
            for L in clash:
                self._remove_drones(L, {d.sysid for d in infos})

        L = P.plan_layer(kind=kind, mission=mission, params=mission.values(), area=area, nofly=nofly,
                         drones=infos, name=name)
        self._check(L)
        self.layers[L.id] = L
        for s in L.drones:
            v = self.core.vehicles[s]
            if not v.task:
                v.task_state = "assigned"
        self._changed()
        self.core.event("info", f"Planned '{L.name}': {len(L.drones)} drone(s), {sum(s['lanes'] for s in L.stats.values())} lanes")
        return L

    def _remove_drones(self, L: P.Layer, sysids: set[int]):
        L.drones = [s for s in L.drones if s not in sysids]
        for d in (L.cells, L.missions, L.fences, L.stats):
            for s in sysids:
                d.pop(s, None)
        if not L.drones:
            self.layers.pop(L.id, None)
        else:
            L.warnings.append("Some drones were moved to another plan; re-plan to re-split the area")

    def _check(self, new: P.Layer):
        """Separation and overlap checks against every other active layer."""
        paths = {}
        for L in list(self.layers.values()) + [new]:
            if L.status not in ACTIVE:
                continue
            for s, items in L.missions.items():
                v = self.core.vehicles.get(s)
                home = (v.home or (v.lat, v.lon)) if v else items[0].lat
                paths[s] = P.path_of(items, home)
        new.warnings = [w for w in new.warnings if "come within" not in w and "overlap" not in w]
        new.warnings += [w for w in P.separation_check(paths, speed=float(new.params.get("speed") or 8))
                         if any(f"{s}" in w for s in new.drones)]
        a = Polygon(new.area)
        for L in self.layers.values():
            if L.id != new.id and L.status in ACTIVE and len(L.area) >= 3 and a.intersects(Polygon(L.area)):
                alt_a, alt_b = float(new.params.get("altitude") or 0), float(L.params.get("altitude") or 0)
                if abs(alt_a - alt_b) < 10:
                    new.warnings.append(f"Area overlaps '{L.name}' at a similar altitude")

    def fence_of(self, sysid: int) -> dict | None:
        """The fence swarmctl last uploaded to this drone ({"inclusion": [...], "exclusions": [...]}), if any."""
        return self.uploaded_fences.get(sysid)

    def delete(self, layer_id: str):
        L = self.layers.get(layer_id)
        if L and L.status == "running":
            raise ValueError("Stop or finish the plan before deleting it")
        if L:
            for s in L.drones:
                v = self.core.vehicles.get(s)
                if v and v.task == layer_id:
                    v.task, v.task_state = None, ""
            del self.layers[layer_id]
            self._changed()

    def set_visible(self, layer_id: str, visible: bool):
        self.layers[layer_id].visible = visible
        self._changed()

    # ------------------------------------------------------------- upload
    async def upload(self, layer_id: str, fences: bool = True) -> dict:
        L = self.layers[layer_id]
        if L.status == "running":
            raise ValueError("Plan is already flying")
        results = {}

        async def one(s):
            v = self.core.vehicles[s]
            if v.airborne:
                return s, "drone is in the air"
            async with self.core.fanout:
                try:
                    home = v.home or (v.lat, v.lon)
                    items = mission_tuples(L.missions[s], home)
                    await self.core.upload_mission(s, items, 0)
                    back = await self.core.download_mission(s, 0)
                    if len(back) != len(items) or not all(_same(a, b) for a, b in zip(items[1:], back[1:])):
                        return s, "read-back did not match"
                    if fences and L.fences.get(s):
                        await self.core.upload_mission(s, fence_tuples(L.fences[s]), 1)
                        self.uploaded_fences[s] = L.fences[s]
                        for k, val in FENCE_PARAMS.items():
                            if not await self.core.param_set(s, k, val):
                                return s, f"could not set {k}"
                    await self.core.param_set(s, "RTL_ALT", self.transit_alt(s) * 100)
                    v.prearm_ok = None     # stale until the drone re-checks with the new fence
                except Exception as e:
                    return s, str(e)
            v.task, v.task_state, v.excluded = L.id, "uploaded", ""
            return s, "ok"

        results = dict(await asyncio.gather(*(one(s) for s in L.drones)))
        ok = [s for s, r in results.items() if r == "ok"]
        if len(ok) == len(L.drones):
            L.status = "uploaded"
        self._changed()
        self.core.event("info" if len(ok) == len(L.drones) else "warn",
                        f"Upload '{L.name}': {len(ok)}/{len(L.drones)} verified" +
                        "".join(f"; drone {s}: {r}" for s, r in results.items() if r != "ok"))
        return results

    # ------------------------------------------------------------- flying
    async def launch(self, layer_id: str, stagger_s: float = 4.0) -> dict:
        L = self.layers[layer_id]
        if L.status != "uploaded":
            raise ValueError("Upload and verify the plan first")
        L.status = "running"
        self._changed()
        for k, s in enumerate(L.drones):
            self._launchers[s] = asyncio.create_task(self._launch_one(L, s, k * stagger_s))
        self.core.event("info", f"Launching '{L.name}': {len(L.drones)} drones, {stagger_s:.0f} s apart")
        return {"ok": True}

    async def _launch_one(self, L: P.Layer, s: int, delay: float):
        v = self.core.vehicles[s]
        await asyncio.sleep(delay)
        while v.paused:                       # paused before take-off: stay on the ground
            await asyncio.sleep(0.5)
        if v.excluded:
            return
        try:
            # enabling the fence makes ArduPilot re-check its position estimate: wait for pre-arm
            for n in range(180):
                if v.prearm_ok or (v.prearm_ok is None and n > 10):   # None: autopilot doesn't report it
                    break
                await asyncio.sleep(0.5)
            else:
                raise RuntimeError("pre-arm checks not passing: " + (v.texts[-1][2] if v.texts else ""))
            if not await self.core.set_mode(s, GUIDED):
                raise RuntimeError("could not enter GUIDED")
            armed = False
            for _ in range(8):                     # real autopilots can refuse briefly (EKF settling)
                if await self.core.arm(s):
                    armed = True
                    break
                await asyncio.sleep(2.0)
            if not armed:
                raise RuntimeError("arming refused (check pre-arm messages)")
            if not await self.core.set_mode(s, AUTO):
                raise RuntimeError("could not enter AUTO")
            v.took_off = False
            for attempt in range(2):
                res = await self.core.command(s, 300, 0, 0)    # MAV_CMD_MISSION_START
                if res != 0:
                    raise RuntimeError("mission start refused")
                v.task_state = "taking_off"
                for _ in range(30):                             # confirm it actually climbs
                    if v.alt > 1.0:
                        break
                    await asyncio.sleep(0.5)
                if v.alt > 1.0:
                    break
            else:
                raise RuntimeError("did not take off after mission start")
        except Exception as e:
            v.excluded = f"launch failed: {e}"
            self.core.event("error", f"Launch failed: {e}", s)
            if v.armed and not v.airborne:
                await self.core.arm(s, False)

    async def abort(self, layer_id: str) -> dict:
        L = self.layers[layer_id]
        for s in L.drones:
            t = self._launchers.pop(s, None)
            if t:
                t.cancel()
        return await self.safety.rtl({"type": "drones", "ids": L.drones})

    # ------------------------------------------------------------- tracking
    def progress(self, L: P.Layer, s: int) -> dict:
        v = self.core.vehicles.get(s)
        items = L.missions.get(s, [])
        lanes = sorted({i.lane for i in items if i.lane is not None})
        if not v or L.status not in ("running", "done"):
            return {"lanes_done": 0, "lanes": len(lanes)}
        seq = v.mission_seq            # mission seq n is items[n-1]
        done = set()
        for n, it in enumerate(items, start=1):
            if it.lane is not None and n < seq:
                done.add(it.lane)
        # a lane counts only once both its ends are passed
        full = {l for l in done if all(n < seq for n, it in enumerate(items, start=1) if it.lane == l)}
        if v.task_state == "landed":
            full = set(lanes) if not v.excluded else full
        return {"lanes_done": len(full), "lanes": len(lanes)}

    def _state(self, L: P.Layer, s: int) -> str:
        v = self.core.vehicles.get(s)
        if v is None:
            return "lost"
        if v.excluded:
            return "excluded"
        if v.paused:
            return "paused"
        prev = v.task_state
        if v.airborne:
            v.took_off = True
        if prev in ("taking_off", "executing", "returning", "landing") and not v.armed:
            if not v.took_off:
                v.excluded = v.excluded or "disarmed before take-off"
                return "excluded"
            return "landed"
        if prev == "landed":
            return "landed"
        if v.mode == AUTO and prev in ("taking_off", "executing", "returning", "landing", "paused"):
            items = L.missions.get(s, [])
            seq = v.mission_seq
            if 1 <= seq <= len(items):
                it = items[seq - 1]
                last_lane = max((n for n, i in enumerate(items, 1) if i.lane is not None), default=0)
                if it.kind == "takeoff" or (seq == 2 and it.kind == "speed"):
                    return "taking_off"
                if it.kind == "land":
                    return "landing"
                return "returning" if seq > last_lane else "executing"
        if v.mode in (RTL,) and v.armed:
            return "returning"
        if v.mode == LAND and v.armed:
            return "landing"
        return prev or "assigned"

    async def _loop(self):
        while True:
            await asyncio.sleep(0.5)
            for L in self.layers.values():
                if L.status != "running":
                    continue
                states = []
                for s in L.drones:
                    v = self.core.vehicles.get(s)
                    if not v or v.task != L.id:
                        states.append("excluded")
                        continue
                    st = self._state(L, s)
                    if st != v.task_state and st not in ("paused", "excluded"):
                        v.task_state = st
                    states.append(st)
                if all(st in ("landed", "excluded") for st in states):
                    L.status = "done"
                    for s in L.drones:
                        v = self.core.vehicles.get(s)
                        if v and v.task == L.id:
                            v.task = None
                    self._changed()
                    self.core.event("info", f"Plan '{L.name}' finished")

