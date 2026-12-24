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

from . import commands as cmds, photos
from . import planner as P
from .crossgrid import CrossGrid
from .geo import distance_m, nearest_on_path
from .missions import REGISTRY
import time

from .vehicle import AUTO, GUIDED, LAND, RTL

ACTIVE = ("saved", "uploaded", "running")


MAX_REACH_M = 10_000  # refuse plans whose area is further than this from a drone's home


class PlanConflict(Exception):
    def __init__(self, msg, layers):
        super().__init__(msg)
        self.layers = layers


def _layer_from_dict(d: dict) -> P.Layer:
    L = P.Layer(id=d["id"], name=d["name"], kind=d["kind"], mission_type=d["mission_type"], params=d["params"],
                area=[tuple(p) for p in d["area"]], nofly=[[tuple(p) for p in nf] for nf in d["nofly"]],
                drones=d["drones"], heading=d["heading"], visible=d.get("visible", True), status=d.get("status", "saved"))
    if L.status == "preview":          # older versions stored unsaved previews as plans
        L.status = "saved"
    L.launch = P.launch_options(d.get("launch"))
    L.cells = {int(k): v for k, v in d["cells"].items()}
    L.missions = {int(k): [P.MissionItem(**i) for i in v] for k, v in d["missions"].items()}
    L.fences = {int(k): v for k, v in d["fences"].items()}
    L.stats = {int(k): v for k, v in d["stats"].items()}
    L.warnings, L.info = d.get("warnings", []), d.get("info", {})
    return L


def mission_tuples(items: list[P.MissionItem], home) -> list[tuple]:
    out = [(0, P.NAV_WAYPOINT, 0, 0, 0, 0, round(home[0] * 1e7), round(home[1] * 1e7), 0.0)]  # seq 0 = home
    for i in items:
        x, y = (int(i.lat), int(i.lon)) if i.raw else (round(i.lat * 1e7), round(i.lon * 1e7))
        out.append((i.frame, i.command, i.p1, i.p2, i.p3, i.p4, x, y, float(i.alt)))
    return out


def _same(a: tuple, b: tuple) -> bool:
    """Is `b`, read back from the drone, what ArduPilot stores for `a`? Compares the command, the frame and
    all seven values (see commands.stored for the whole numbers and dropped fields ArduPilot makes)."""
    return not cmds.difference(a, b)


def readback_problem(sent: list[tuple], back: list[tuple]) -> str:
    """'' when the whole mission came back right, else the first thing that is wrong. Item 0 is home,
    which the drone sets itself."""
    if len(back) != len(sent):
        return f"read-back did not match: {len(back)} items instead of {len(sent)}"
    for n, (a, b) in enumerate(zip(sent[1:], back[1:]), 1):
        if why := cmds.difference(a, b):
            return f"read-back did not match at item {n} ({cmds.label(a[1])}): {why}"
    return ""


class TaskEngine:
    def __init__(self, core, safety, transit_base: float = 50.0, transit_step: float = 5.0, transit_levels: int = 8):
        self.core = core
        self.safety = safety
        self.transit_base, self.transit_step, self.transit_levels = transit_base, transit_step, transit_levels
        self.layers: dict[str, P.Layer] = {}
        self.flyers: dict[str, object] = {}     # mission type -> what flies it, when it isn't one mission per drone (route.py)
        self.cross = CrossGrid(core, self)      # keeps the drones of a timed cross grid in step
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
        self._landq: dict[str, dict] = {}       # layer id -> landing queue state
        # layer id -> sysid -> {"step", "n", "of", "error", "t"}: what each drone's upload is doing right now
        self.uploads: dict[str, dict[int, dict]] = {}

    async def start(self):
        self.core._tasks.append(asyncio.create_task(self._loop()))
        self.core._tasks.append(asyncio.create_task(self.cross.loop()))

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
    def compute(self, *, kind: str, mission_type: str, params: dict, area, nofly, drones: list[int],
                name: str = "", launch: dict | None = None) -> tuple[P.Layer, list[P.Layer]]:
        """Plan a layer without storing anything or touching any drone. Returns the layer and
        the saved plans that already hold some of these drones."""
        if mission_type not in REGISTRY:
            raise ValueError(f"Unknown mission type {mission_type}")
        mission = REGISTRY[mission_type](**params)
        opts = P.launch_options(launch)
        if mission.needs_area:
            if len(area) < 3:
                raise ValueError("Draw the area first")
            centre = list(Polygon(area).centroid.coords)[0]
        else:
            if not mission.points:
                raise ValueError("Click at least two points on the map")
            centre = float(mission.points[0]["lat"]), float(mission.points[0]["lon"])
        if not drones:
            raise ValueError("Pick at least one drone")
        infos = []
        for s in drones:
            v = self.core.vehicles.get(int(s))
            if v is None:
                raise ValueError(f"Drone {s} is not connected")
            home = v.home or ((v.lat, v.lon) if not v.position_problem() else None)
            if home is None:
                raise ValueError(f"Drone {s} has no position yet")
            far = distance_m(home[0], home[1], centre[0], centre[1])
            if far > MAX_REACH_M:
                raise ValueError(f"The {'area' if mission.needs_area else 'route'} is {far / 1000:.1f} km from {v.name}'s home "
                                 f"(limit {MAX_REACH_M / 1000:.0f} km). Draw it near the drones.")
            infos.append(P.DroneInfo(int(s), home, weight=float(v.profile.get("endurance_min") or 1.0),
                                     transit_alt=self.transit_alt(int(s)), profile=v.profile))
        if mission.plan_layer:
            L = mission.plan_layer(kind=kind, area=area, nofly=nofly, drones=infos, name=name)
        else:
            L = P.plan_layer(kind=kind, mission=mission, params=mission.values(), area=area, nofly=nofly,
                             drones=infos, name=name)
        L.launch = opts
        if opts["landing"] != "finish":
            # long enough for every other drone of the plan to land first (about a minute each)
            P.add_land_holds(L, min(900.0, max(120.0, 75.0 * len(infos))))
        self._check(L)
        ids = {d.sysid for d in infos}
        clash = [O for O in self.layers.values() if O.status in ACTIVE and set(O.drones) & ids]
        return L, clash

    def preview(self, **req) -> dict:
        """Read-only: the plan as it would be saved, for the editor. Nothing is stored."""
        L, clash = self.compute(**req)
        d = L.to_dict()
        d["clash"] = [{"id": O.id, "name": O.name, "status": O.status, "drones": sorted(set(O.drones) & set(L.drones))}
                      for O in clash]
        return d

    def plan(self, *, replace: bool = False, **req) -> P.Layer:
        """Save a plan: re-plan from the request (never from an older preview), then store it once."""
        L, clash = self.compute(**req)
        busy = [O for O in clash if O.status != "saved"]
        if busy:
            raise ValueError(f"Drone(s) {', '.join(map(str, sorted(set(busy[0].drones) & set(L.drones))))} "
                             f"are already uploaded or flying in '{busy[0].name}'")
        if clash and not replace:
            raise PlanConflict("Some of these drones are already in another plan", [O.id for O in clash])
        for O in clash:                       # only now, with the new plan valid, change the others
            self._remove_drones(O, set(L.drones))
        self.layers[L.id] = L
        for s in L.drones:
            v = self.core.vehicles[s]
            if not v.task:
                v.task_state = "assigned"
        self._changed()
        self.core.event("info", f"Saved '{L.name}': {len(L.drones)} drone(s), {sum(s['lanes'] for s in L.stats.values())} lanes")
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
        paths, together = {}, []
        for L in list(self.layers.values()) + [new]:
            if L.status not in ACTIVE:
                continue
            if L.info.get("paths"):            # flown together in formation, which is checked when it is planned
                paths.update({s: L.info["paths"][str(s)] for s in L.drones})
                together.append(set(L.drones))
                continue
            for s, items in L.missions.items():
                v = self.core.vehicles.get(s)
                home = v.home if v else None
                if not home and v and not v.position_problem():
                    home = (v.lat, v.lon)
                if not home:
                    home = next(((it.lat, it.lon) for it in reversed(items)
                                 if it.command == P.NAV_LAND and (it.lat or it.lon)), None)
                if not home:
                    raise ValueError(f"Missing reference position for drone {s} in {L.name}")
                paths[s] = P.path_of(items, home)
            if L.info.get("timing"):           # timed to pass each other; checked in time when it is planned
                together.append(set(L.drones))
        new.warnings = [w for w in new.warnings if "come within" not in w and "overlap" not in w]
        speed = float(new.params.get("speed") or 5)
        opts = new.launch or P.launch_options(None)
        starts = P.launch_offsets(new.drones, opts, speed, {s: self.transit_alt(s) for s in new.drones})
        new.warnings += [w for w in P.separation_check(paths, speed=speed, starts=starts,
                                                       landing_queued=opts["landing"] != "finish", together=together)
                         if any(f" {s} " in f" {w.replace(',', ' ')} " for s in new.drones)]
        if new.info.get("timing"):
            new.warnings += self._way_out(new, paths, speed, starts)
        a = Polygon(new.area)
        for L in self.layers.values():
            if L.id != new.id and L.status in ACTIVE and len(L.area) >= 3 and a.intersects(Polygon(L.area)):
                alt_a, alt_b = float(new.params.get("altitude") or 0), float(L.params.get("altitude") or 0)
                if abs(alt_a - alt_b) < 10:
                    new.warnings.append(f"Area overlaps '{L.name}' at a similar altitude")

    def _way_out(self, L, paths, speed, starts) -> list[str]:
        """A timed cross grid from take-off until everybody waits above its first line."""
        out = {}
        for s, items in L.missions.items():
            n = next(k for k, it in enumerate(items) if it.kind == "start_hold")
            out[s] = P.path_of(items[:n], paths[s][0][:2])
        warn = P.separation_check(out, speed=speed, starts=starts)
        for s, wait in ((s, p[-1]) for s, p in out.items()):
            for o, p in out.items():
                if o != s and any(abs(q[2] - wait[2]) < 4 for q in p[1:]) and \
                        nearest_on_path(p, *wait[:2])[0] < 10:
                    warn.append(f"Drones {o} and {s} come within 10 m on the way to the start")
        return warn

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
            self.uploads.pop(layer_id, None)
            self._changed()

    def forget(self, ids: set[int], plans: bool = False):
        """These simulated drones are being removed. Their plans go back to "saved", since the next drones with
        the same numbers don't hold the missions. With `plans`, delete every plan made for simulated drones."""
        for s in ids:
            if job := self._launchers.pop(s, None):
                job.cancel()
        changed = False
        for L in list(self.layers.values()):
            if plans and L.info.get("simulated"):
                del self.layers[L.id]
            elif L.drones and set(L.drones) <= ids and L.status in ("uploaded", "running"):
                L.status = "saved"
            else:
                continue
            self.uploads.pop(L.id, None)
            self._landq.pop(L.id, None)
            changed = True
        if changed:
            self._changed()

    def set_visible(self, layer_id: str, visible: bool):
        self.layers[layer_id].visible = visible
        self._changed()

    # ------------------------------------------------------------- upload
    UPLOAD_STEPS = ("queued", "mission", "readback", "params", "verified", "failed")

    def upload_status(self, layer_id: str) -> dict:
        return {str(s): dict(st) for s, st in self.uploads.get(layer_id, {}).items()}

    def airborne_write_problem(self, L, v) -> str:
        """Why a mission can't be written to this flying drone right now ('' = it can)."""
        if v.mode == AUTO:
            return "flying a mission in AUTO: Pause it or switch to LOITER, then write"
        other = self.layers.get(v.task) if v.task and v.task != L.id else None
        if other and other.status == "running" and not v.excluded:
            return f"still in running plan '{other.name}': stop it first"
        if reason := v.position_problem():
            return reason
        if not v.home:
            return "no home position from the drone yet"
        return ""

    async def upload(self, layer_id: str, only: list[int] | None = None) -> dict:
        """Upload, read back and compare each drone's mission. Each drone reports its own step as it goes
        (see upload_status). `only` re-sends just those drones, keeping the others' results.
        No geofence is written and no FENCE_* parameter is touched: the drone keeps its own fence settings."""
        L = self.layers[layer_id]
        if L.status == "running":
            raise ValueError("Plan is already flying")
        todo = [s for s in L.drones if only is None or s in set(only)]
        if not todo:
            raise ValueError("None of those drones are in this plan")
        st = self.uploads.setdefault(L.id, {})
        for s in list(st):
            if s not in L.drones:
                st.pop(s)
        for s in todo:
            st[s] = {"step": "queued", "n": 0, "of": 0, "error": "", "t": time.time()}

        def step(s, name, n=0, of=0):
            st[s].update(step=name, n=n, of=of, t=time.time())

        async def one(s):
            v = self.core.vehicles.get(s)
            if v is None or not v.connected:
                return s, "no link to the drone"
            in_air = v.airborne
            if in_air:
                # Writing in the air, like Mission Planner's Write. It must not change what the drone is
                # flying right now.
                if reason := self.airborne_write_problem(L, v):
                    return s, reason
            async with self.core.fanout:
                try:
                    if in_air:
                        if not v.airborne:
                            return s, "flight state changed. Write again"
                        home = v.home
                    else:
                        # The first packet after a link outage can precede the heartbeat and GPS.
                        for _ in range(30):
                            if not v.connected or (not v.position_problem() and v.grounded):
                                break
                            await asyncio.sleep(0.1)
                        if self.core.vehicles.get(s) is not v or not v.grounded:
                            return s, "vehicle changed or ground state unconfirmed"
                        if reason := v.position_problem():
                            return s, reason
                        home = v.home or (v.lat, v.lon)
                    items = mission_tuples(L.missions[s], home)
                    if not L.missions[s]:         # a follower flies in formation and has no mission of its own
                        items = []
                    if items:
                        step(s, "mission", 0, len(items))
                        await self.core.upload_mission(s, items, 0, progress=lambda n, of: step(s, "mission", n, of))
                        step(s, "readback", 0, len(items))
                        back = await self.core.download_mission(s, 0, progress=lambda n, of: step(s, "readback", n, of))
                        if why := readback_problem(items, back):
                            return s, why
                    step(s, "params")
                    # ArduCopter 4.7 renamed RTL_ALT (cm) to RTL_ALT_M (m)
                    if not await self.core.param_set(s, "RTL_ALT", self.transit_alt(s) * 100) and \
                            not await self.core.param_set(s, "RTL_ALT_M", self.transit_alt(s)):
                        return s, "the return height (RTL_ALT) was not confirmed. Write again"
                except Exception as e:
                    return s, str(e) or type(e).__name__
            v.task, v.task_state, v.excluded = L.id, "uploaded", ""
            return s, "ok"

        async def guarded(s):
            s, r = await one(s)
            if r == "ok":
                step(s, "verified")
            else:
                st[s].update(step="failed", error=r, t=time.time())
            self.version += 1          # the UI re-reads upload states with the plans
            return s, r

        results = dict(await asyncio.gather(*(guarded(s) for s in todo)))
        verified = [s for s in L.drones if st.get(s, {}).get("step") == "verified"]
        L.status = "uploaded" if len(verified) == len(L.drones) else "saved"
        self._changed()
        bad = {s: r for s, r in results.items() if r != "ok"}
        self.core.event("info" if not bad else "warn",
                        f"Upload '{L.name}': {len(verified)}/{len(L.drones)} verified" +
                        "".join(f"; drone {s}: {r}" for s, r in bad.items()))
        return results

    def drop_failed(self, layer_id: str) -> dict:
        """Take the drones whose upload failed out of the plan, so the verified ones can launch.
        Their cells are not flown."""
        L = self.layers[layer_id]
        st = self.uploads.get(L.id, {})
        bad = {s for s in L.drones if st.get(s, {}).get("step") != "verified"}
        ok = [s for s in L.drones if s not in bad]
        if not ok:
            raise ValueError("No drone in this plan has a verified upload")
        if not bad:
            return {"dropped": []}
        self._remove_drones(L, bad)
        L.warnings = [w for w in L.warnings if "moved to another plan" not in w]
        L.warnings.append(f"Drone(s) {', '.join(map(str, sorted(bad)))} left out after a failed upload: their cells are not flown")
        for s in bad:
            st.pop(s, None)
        L.status = "uploaded"
        self._changed()
        self.core.event("warn", f"'{L.name}': left out drone(s) {', '.join(map(str, sorted(bad)))}; {len(ok)} ready to launch")
        return {"dropped": sorted(bad)}

    # ------------------------------------------------------------- flying
    async def camera_check(self, layer_id: str) -> dict[int, list[str]]:
        """What is missing in ArduPilot, per drone, for this plan's camera, gimbal, servo and relay commands."""
        L = self.layers[layer_id]
        ids = [s for s in L.drones if s in self.core.vehicles]
        flyer = self.flyers.get(L.mission_type)

        def job(s):
            items, guided = flyer.camera_items(L, s) if flyer else (L.missions.get(s, []), False)
            return photos.setup_problems(self.core, s, items, guided=guided)
        res = await asyncio.gather(*(job(s) for s in ids))
        return {s: why for s, why in zip(ids, res) if why}

    async def launch(self, layer_id: str, stagger_s: float | None = None, skip_camera: bool = False) -> dict:
        L = self.layers[layer_id]
        if L.status != "uploaded":
            raise ValueError("Write and verify the mission first")
        for s in L.drones:
            v = self.core.vehicles.get(s)
            problem = self.start_problem(v) if v else "Missing drone"
            if problem:
                raise ValueError(f"Drone {s} - {problem}")
        flyer = self.flyers.get(L.mission_type)
        if flyer and (problem := flyer.launch_problem(L)):
            raise ValueError(problem)
        if not skip_camera and (missing := await self.camera_check(layer_id)):
            raise ValueError("; ".join(f"Drone {s} - {why[0]}" for s, why in missing.items()))
        if L.status != "uploaded":                # launched twice while the cameras were being checked
            raise ValueError("The plan changed while the cameras were being checked. Try again")
        for s in L.drones:
            self.core.vehicles[s].photos.clear()
        o = dict(L.launch or P.launch_options(None))
        if stagger_s is not None:                 # explicit gap (tests, scripts)
            o.update(takeoff="gap", gap_s=float(stagger_s))
        L.status = "running"
        self._landq.pop(L.id, None)
        self._changed()
        if flyer:
            self.core.event("info", f"Launching '{L.name}'")
            flyer.start(L)
            return {"ok": True}
        order = list(L.drones)
        for k, s in enumerate(order):
            if o["takeoff"] == "waves":
                delay, after = (k // o["wave_size"]) * o["wave_gap_s"], None
            elif o["takeoff"] == "distance":
                delay, after = 0.0, (order[k - 1] if k else None)
            else:
                delay, after = k * o["gap_s"], None
            self._launchers[s] = asyncio.create_task(self._launch_one(L, s, delay, after, o["clear_m"]))
        how = {"gap": f"{o['gap_s']:g} s apart", "waves": f"in waves of {o['wave_size']}, {o['wave_gap_s']:g} s apart",
               "distance": f"each once the previous one is {o['clear_m']:g} m clear"}[o["takeoff"]]
        land = {"finish": "landing as they finish", "queue": "landing one at a time",
                "battery": "landing one at a time, lowest battery first"}[o["landing"]]
        self.core.event("info", f"Launching '{L.name}': {len(order)} drone(s) {how}, {land}" if len(order) > 1
                        else f"Launching '{L.name}'")
        return {"ok": True}

    @staticmethod
    def start_problem(v) -> str:
        """Ground drones take off; drones already flying start the mission where they are."""
        if v.flight_state == "Flying":
            return v.position_problem() or ("flying a mission in AUTO" if v.mode == AUTO else "")
        return v.launch_problem()

    async def _start_in_air(self, s: int, v):
        """Like Mission Planner: from item 1, switch to AUTO and start. No arming, no take-off wait."""
        if not await self.core.set_current(s, 1):
            raise RuntimeError("drone did not accept mission item 1")
        if not await self.core.set_mode(s, AUTO):
            raise RuntimeError("could not enter AUTO")
        if await self.core.command(s, 300, 0, 0) != 0:      # MAV_CMD_MISSION_START
            raise RuntimeError("mission start refused")
        v.took_off = True
        v.task_state = "executing"

    async def _wait_clear(self, s: int, prev: int, clear_m: float):
        """Distance-based take-off: wait until the previous drone has flown clear_m from this drone's
        launch spot (or dropped out). Raises after 5 minutes."""
        v, p = self.core.vehicles[s], self.core.vehicles.get(prev)
        home = v.home or (v.lat, v.lon)
        end = time.monotonic() + 300
        while time.monotonic() < end:
            if p is None or p.excluded or p.task != v.task or p.task_state == "landed":
                return
            if p.airborne and p.lat is not None and distance_m(home[0], home[1], p.lat, p.lon) >= clear_m:
                return
            await asyncio.sleep(0.5)
        raise RuntimeError(f"drone {prev} never got {clear_m:g} m clear of this launch spot")

    async def _launch_one(self, L: P.Layer, s: int, delay: float, after: int | None = None, clear_m: float = 15.0):
        v = self.core.vehicles[s]
        try:
            await asyncio.sleep(delay)
            if after is not None:
                v.task_state = "waiting to take off"
                await self._wait_clear(s, after, clear_m)
            while v.paused:                       # paused before take-off: stay on the ground
                await asyncio.sleep(0.5)
            if v.excluded:
                return
            if v.flight_state == "Flying":
                if problem := self.start_problem(v):
                    raise RuntimeError(problem)
                await self._start_in_air(s, v)
                return
            # wait for pre-arm checks (the EKF can still be settling)
            for n in range(180):
                if not v.launch_problem():
                    break
                await asyncio.sleep(0.5)
            else:
                raise RuntimeError("pre-arm checks not passing: " + (v.texts[-1][2] if v.texts else ""))
            if not await self.core.set_mode(s, GUIDED):
                raise RuntimeError("could not enter GUIDED")
            armed = False
            for _ in range(8):                     # real autopilots can refuse briefly (EKF settling)
                if v.paused or v.excluded or v.launch_problem():
                    raise RuntimeError(v.launch_problem() or "Launch interrupted")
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
                if v.paused or v.excluded or v.launch_problem():
                    raise RuntimeError(v.launch_problem() or "Launch interrupted")
                res = await self.core.command(s, 300, 0, 0)    # MAV_CMD_MISSION_START
                if res != 0:
                    raise RuntimeError("mission start refused")
                v.task_state = "taking_off"
                # confirm it left the ground. ArduCopter reports TAKEOFF (not IN_AIR) for the whole climb
                # to the take-off altitude, which can take well over 15 s: that counts as off the ground.
                for _ in range(30):
                    if v.airborne:
                        break
                    await asyncio.sleep(0.5)
                if v.airborne:
                    break
            else:
                raise RuntimeError("did not take off after mission start")
        except Exception as e:
            v.excluded = f"launch failed: {e}"
            self.core.event("error", f"Launch failed: {e}", s)
            if v.armed and v.grounded:
                await self.core.arm(s, False)

    async def _landing_queue(self, L: P.Layer):
        """Queued landing. Each mission holds (LOITER_TIME) at its transit height above its own landing
        spot. One drone at a time is released by setting its current item to the LAND that follows;
        the next is released once that one has disarmed. Order: first to arrive, or lowest battery."""
        o = L.launch or P.launch_options(None)
        if o["landing"] == "finish":
            return
        q = self._landq.setdefault(L.id, {"landing": set(), "waiting": {}})
        for s in L.drones:
            v = self.core.vehicles.get(s)
            items = L.missions.get(s, [])
            hold = next((n for n, it in enumerate(items, 1) if it.kind == "land_hold"), None)
            if v is None or hold is None or v.task != L.id or v.excluded:
                q["landing"].discard(s)
                q["waiting"].pop(s, None)
                continue
            if s in q["landing"]:
                if not v.armed:
                    q["landing"].discard(s)
                continue
            if v.armed and v.mission_seq > hold:           # released, or the hold timed out on its own
                q["waiting"].pop(s, None)
                q["landing"].add(s)
            elif v.mode == AUTO and v.mission_seq == hold and s not in q["waiting"]:
                q["waiting"][s] = time.monotonic()
        busy = any(self.core.vehicles[x].armed for x in q["landing"] if x in self.core.vehicles)
        ready = [x for x in q["waiting"] if self.core.vehicles[x].mode == AUTO and not self.core.vehicles[x].paused]
        if ready and not busy:
            key = (lambda x: self.core.vehicles[x].battery if self.core.vehicles[x].battery is not None else 999) \
                if o["landing"] == "battery" else (lambda x: q["waiting"][x])
            nxt = min(ready, key=key)
            hold = next(n for n, it in enumerate(L.missions[nxt], 1) if it.kind == "land_hold")
            if await self.core.set_current(nxt, hold + 1):
                del q["waiting"][nxt]
                q["landing"].add(nxt)
                self.core.event("info", "Cleared to land", nxt)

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
        if prev in ("taking_off", "waiting for the others", "executing", "returning", "landing", "holding to land") and v.flight_state == "Grounded":
            if not v.took_off:
                v.excluded = v.excluded or "disarmed before take-off"
                return "excluded"
            return "landed"
        if prev == "landed":
            return "landed"
        if v.mode == AUTO and prev in ("taking_off", "waiting for the others", "executing", "returning", "landing", "holding to land", "paused"):
            items = L.missions.get(s, [])
            seq = v.mission_seq
            if 1 <= seq <= len(items):
                it = items[seq - 1]
                last_lane = max((n for n, i in enumerate(items, 1) if i.lane is not None), default=0)
                if it.kind == "takeoff" or (seq == 2 and it.kind == "speed"):
                    return "taking_off"
                if it.kind == "start_hold":
                    return "waiting for the others"
                if it.kind == "start_rtl":
                    return "returning"
                if it.kind == "land":
                    return "landing"
                if it.kind == "land_hold":
                    return "holding to land"
                return "returning" if seq > last_lane else "executing"
        if v.mode in (RTL,) and v.armed:
            return "returning"
        if v.mode == LAND and v.armed:
            return "landing"
        return prev or "assigned"

    async def _loop(self):
        while True:
            await asyncio.sleep(0.5)
            for L in list(self.layers.values()):
                if L.status != "running" or L.mission_type in self.flyers:
                    continue
                await self._landing_queue(L)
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

