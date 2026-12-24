"""Local web server: serves the UI and a WebSocket API.

Everything the UI does goes through this API, so scripts and other tools can
drive swarmctl exactly the way the UI does.
"""
from __future__ import annotations

import asyncio
import json
import logging
import time
from pathlib import Path

from aiohttp import WSMsgType, web

import math

from . import __version__, camera, commands
from .behaviors import BEHAVIORS
from .behaviors.formation import Formation
from .geo import LocalFrame
from .missions import REGISTRY
from .planner import LAUNCH_DEFAULTS
from .practice import SHAPES, first_formation
from .fast_route import FastRoute, validate_route
from .tasks import PlanConflict
from .vehicle import MODE_IDS

log = logging.getLogger("swarmctl.server")
WEB = Path(__file__).parent / "web"


async def practice(request):
    shape = request.match_info["shape"]
    if shape not in SHAPES:
        raise web.HTTPNotFound()
    return web.json_response(first_formation(shape))


class Server:
    def __init__(self, core, safety, tasks, host="127.0.0.1", port=8080, sim=None, on_quit=None,
                 conns=None, behaviors=None, flight=None, routes=None):
        self.core, self.safety, self.tasks = core, safety, tasks
        self.conns, self.behaviors, self.flight = conns, behaviors, flight
        self.routes = routes
        self.sim = sim
        self.on_quit = on_quit
        self.host, self.port = host, port
        self.clients: set[web.WebSocketResponse] = set()
        self.app = web.Application()
        self.app.router.add_get("/ws", self.ws)
        self.app.router.add_get("/practice/first-formation/{shape}", practice)
        self.app.router.add_get("/", lambda r: web.FileResponse(WEB / "index.html"))
        self.app.router.add_static("/", WEB)

    async def start(self):
        runner = web.AppRunner(self.app)
        await runner.setup()
        await web.TCPSite(runner, self.host, self.port).start()
        self.core._tasks.append(asyncio.create_task(self._push()))

    # ------------------------------------------------------------- push
    def snapshot(self) -> dict:
        prog = {}
        for L in self.tasks.layers.values():
            prog[L.id] = {str(s): self.tasks.progress(L, s) for s in L.drones}
        return {
            "type": "snapshot", "t": time.time(),
            "vehicles": [dict(v.to_dict(), takeoff_problem=self.flight.takeoff_problem(v) if self.flight else "")
                         for v in sorted(self.core.vehicles.values(), key=lambda v: v.sysid)],
            "groups": self.core.groups,
            "links": self.core.link_health(),
            "layers_version": self.tasks.version,
            "progress": prog,
            "uploads": {L.id: self.tasks.upload_status(L.id) for L in self.tasks.layers.values() if L.id in self.tasks.uploads},
            "sim": self.sim.status() if self.sim else None,
            "behaviors": self.behaviors.status() if self.behaviors else [],
            "routes": {**(self.routes.status() if self.routes else {}), **self.tasks.cross.status()},
            "moves": self.flight.moves_status() if self.flight else {},
        }

    async def _push(self):
        tick = 0
        sent_version = {}
        last_event = {}
        while True:
            await asyncio.sleep(0.2)
            tick += 1
            if not self.clients:
                continue
            snap = self.snapshot()
            trails = None
            if tick % 5 == 0:
                trails = {"type": "trails", "trails": {str(v.sysid): v.trail[-200:] for v in self.core.vehicles.values()},
                          "photos": {str(v.sysid): [[round(p[1], 6), round(p[2], 6)] for p in v.photos[-600:]]
                                     for v in self.core.vehicles.values() if v.photos}}
            for ws in list(self.clients):
                try:
                    le = last_event.get(ws, 0)
                    snap["events"] = [e for e in self.core.events if e["id"] > le]
                    if snap["events"]:
                        last_event[ws] = snap["events"][-1]["id"]
                    await ws.send_str(json.dumps(snap))
                    if sent_version.get(ws) != self.tasks.version:
                        sent_version[ws] = self.tasks.version
                        await ws.send_str(json.dumps({"type": "layers", "layers": self.tasks.layer_list()}))
                    if trails:
                        await ws.send_str(json.dumps(trails))
                except Exception:
                    self.clients.discard(ws)

    # ------------------------------------------------------------- API
    async def ws(self, request):
        ws = web.WebSocketResponse(heartbeat=10)
        await ws.prepare(request)
        self.clients.add(ws)
        await ws.send_str(json.dumps({"type": "hello", "version": __version__, "missions": [m.describe() for m in REGISTRY.values()],
                                      "behaviors": [b.describe() for b in BEHAVIORS.values()],
                                      "modes": sorted(MODE_IDS), "launch_defaults": LAUNCH_DEFAULTS,
                                      "cameras": camera.describe(), "commands": commands.describe()}))
        try:
            async for msg in ws:
                if msg.type != WSMsgType.TEXT:
                    continue
                req = json.loads(msg.data)
                asyncio.ensure_future(self._handle(ws, req))
        finally:
            self.clients.discard(ws)
        return ws

    async def _handle(self, ws, req):
        rid = req.get("id")
        try:
            result = await self.dispatch(req)
            reply = {"type": "reply", "id": rid, "ok": True, "result": result}
        except PlanConflict as e:
            reply = {"type": "reply", "id": rid, "ok": False, "error": str(e), "conflict": e.layers}
        except Exception as e:
            log.exception("op %s failed", req.get("op"))
            reply = {"type": "reply", "id": rid, "ok": False, "error": str(e)}
        try:
            await ws.send_str(json.dumps(reply, default=str))
        except Exception:
            pass

    async def dispatch(self, r: dict):
        op = r.get("op")
        c, s, t = self.core, self.safety, self.tasks
        if op in ("pause", "land", "rtl", "disarm") and self.flight:
            self.flight.cancel_takeoffs(c.scope_ids(r.get("scope")))
        if op == "vehicle_messages":
            v = c.vehicles[int(r["sysid"])]
            epoch = time.time() - time.monotonic()
            return [{"time": epoch + ts, "severity": severity, "text": text}
                    for ts, severity, text in reversed(v.texts)]
        if op == "pause":
            return await s.pause(r.get("scope"))
        if op == "resume_report":
            return s.resume_report(r.get("scope"))
        if op == "resume":
            return await s.resume(r.get("scope"), r.get("only_ready", True))
        if op == "rtl":
            return await s.rtl(r.get("scope"))
        if op == "land":
            return await s.land(r.get("scope"))
        if op == "kill":
            if r.get("confirm") != "KILL":
                raise ValueError("Kill needs confirmation")
            if self.flight:
                self.flight.cancel_takeoffs([int(r["sysid"])])
            return await s.kill(int(r["sysid"]))
        if op == "mode":
            sysid = int(r["sysid"])
            if not await c.set_mode(sysid, MODE_IDS[r["mode"]]):
                v = c.vehicles.get(sysid)
                last = v.texts[-1][2] if v and v.texts else ""
                raise ValueError(f"the drone refused {r['mode']}" + (f" ({last})" if last else ""))
            return {}
        if op == "set_group":
            c.set_group([int(x) for x in r["ids"]], r.get("group", ""))
            return {}
        if op == "rename":
            c.vehicles[int(r["sysid"])].name = r.get("name", "")
            c.save_registry()
            return {}
        if op == "set_profile":
            c.vehicles[int(r["sysid"])].profile.update(r.get("profile", {}))
            c.save_registry()
            return {}
        if op in ("plan", "plan_save", "plan_preview"):
            req = dict(kind=r["kind"], mission_type=r["mission_type"], params=r.get("params", {}),
                       area=[tuple(p) for p in r["area"]], nofly=[[tuple(p) for p in nf] for nf in r.get("nofly", [])],
                       drones=[int(x) for x in r["drones"]], name=r.get("name", ""), launch=r.get("launch"))
            if op == "plan_preview":            # read-only: nothing stored, no drone touched
                return {"rev": r.get("rev"), "layer": t.preview(**req)}
            L = t.plan(replace=r.get("replace", False), **req)
            if self.sim and set(L.drones) <= set(self.sim.sysids):
                L.info["simulated"] = True      # so that resetting the simulation can clear it
                t._changed()
            return {"layer_id": L.id, "warnings": L.warnings, "rev": r.get("rev")}
        if op == "survey_grid":                 # read-only lanes before any drone is assigned
            from .planner import survey_grid
            g = survey_grid([tuple(p) for p in r["area"]], [[tuple(p) for p in nf] for nf in r.get("nofly", [])],
                            float(r.get("spacing") or 0), r.get("heading"))
            g["rev"] = r.get("rev")
            return g
        if op == "delete_layer":
            t.delete(r["layer_id"])
            return {}
        if op == "set_visible":
            t.set_visible(r["layer_id"], bool(r["visible"]))
            return {}
        if op == "check_failsafes":
            from . import failsafes
            return await failsafes.read(c, c.vehicles[int(r["sysid"])])
        if op == "upload":
            only = r.get("only")
            return await t.upload(r["layer_id"], [int(x) for x in only] if only else None)
        if op == "drop_failed":
            return t.drop_failed(r["layer_id"])
        if op == "launch":
            return await t.launch(r["layer_id"], float(r["stagger"]) if r.get("stagger") is not None else None,
                                  skip_camera=bool(r.get("skip_camera")))
        if op == "camera_check":                # reads settings only
            return {str(s): why for s, why in (await t.camera_check(r["layer_id"])).items()}
        if op == "camera_math":                 # height <-> ground detail and the live numbers
            cam = camera.Camera.from_dict(r.get("camera"))
            height = float(r["height"]) if r.get("height") else cam.height_for(float(r["detail"]))
            return dict(camera.numbers(cam, height, float(r.get("front", 80)), float(r.get("side", 70)),
                                       float(r.get("speed", 5)), r.get("line_spacing") or None), height=height)
        if op == "grid_preview":                # read-only lines before any drone is assigned
            from .survey import grid_preview
            m = REGISTRY["Photo grid"](**r.get("params", {}))
            return dict(grid_preview([tuple(p) for p in r["area"]], [[tuple(p) for p in nf] for nf in r.get("nofly", [])],
                                     m.values()), rev=r.get("rev"))
        if op == "route_land":
            return self.routes.land(r["layer_id"])
        if op == "route_continue":
            return self.routes.carry_on(r["layer_id"])
        if op == "abort":
            return await t.abort(r["layer_id"])
        # ---- connections
        if op == "connections":
            return self.conns.status()
        if op == "conn_add":
            return await self.conns.add(r["spec"], save=r.get("save", True))
        if op == "conn_remove":
            return self.conns.remove(r["name"])
        if op == "conn_scan":
            return await self.conns.scan(all_ports=r.get("all", True))
        if op == "conn_connect_all":
            return await self.conns.connect_all(r.get("devices"))
        if op == "conn_settings":
            self.conns.set_settings(**{k: v for k, v in r.items() if k not in ("op", "id")})
            return self.conns.status()
        if op == "conn_announce":
            self.conns.announce()
            return self.conns.status()
        if op == "conn_add_bridge":
            return await self.conns.add_bridge(r["ip"])
        # ---- hands-on flight
        f = self.flight
        if op == "altitudes":
            targets = {int(k): v for k, v in r["targets"].items()}
            simulated = set(self.sim.sysids if self.sim else [])
            if any((s in simulated) != r.get("simulation") for s in targets):
                raise ValueError("Review the selection. Use simulated or live drones separately.")
            return f.set_altitudes(targets, r.get("run"), r.get("revision"))
        if op == "takeoff":
            ids = set(self.core.scope_ids(r.get("scope")))
            simulated = ids.intersection(self.sim.sysids if self.sim else [])
            if simulated and simulated != ids:
                raise ValueError("Select simulated or live drones separately")
            if "simulation" in r and bool(simulated) != r["simulation"]:
                raise ValueError("Target changed. Check the recipients again.")
            return await f.takeoff({"type": "drones", "ids": sorted(ids)}, float(r.get("alt", 10)))
        if op == "scope_mode":
            return await f.set_mode(r.get("scope"), r["mode"])
        if op == "disarm":
            return await f.disarm(r.get("scope"))
        if op == "relocate":
            alt = r.get("alt")
            return await f.relocate(int(r["sysid"]), float(r["lat"]), float(r["lon"]),
                                    float(alt) if alt not in (None, "") else None)
        if op == "fly_to":
            if r.get("run") is not None:
                run = self.behaviors.runs.get(r["run"])
                if (not run or run.state != "running" or run.leader_id is None
                        or r.get("scope") != {"type": "drones", "ids": [run.leader_id]}):
                    raise ValueError("The formation or leader changed. Choose a destination again.")
            alt = r.get("alt")
            return await f.fly_to(r.get("scope"), float(r["lat"]), float(r["lon"]),
                                  float(alt) if alt not in (None, "") else None)
        # ---- behaviors
        b = self.behaviors
        if op in ("beh_check", "beh_start"):
            leader = _int(r.get("leader"))
            followers = [int(x) for x in r.get("followers", [])]
            offsets = {int(k): tuple(v) for k, v in r.get("offsets", {}).items()}
            ids = followers + ([leader] if leader is not None else [])
            simulated = set(ids).intersection(self.sim.sysids if self.sim else [])
            problems = []
            if "members" in r and sorted(ids) != sorted(r["members"]):
                problems.append("Participants changed. Review the formation.")
            if simulated and len(simulated) != len(set(ids)):
                problems.append("Keep simulated and connected drones in separate formations.")
            if "simulated" in r and simulated != set(r["simulated"]):
                problems.append("The simulation changed. Review the formation.")
            if not problems:
                problems = b.check(r["kind"], leader, followers, offsets)
            if not problems and leader in c.vehicles and r["kind"] == "Formation (ground-driven)":
                ref = c.vehicles[leader]
                minimum = float(r.get("params", {}).get("min_alt", 5))
                for sid in ids:
                    if reason := c.vehicles[sid].position_problem():
                        problems.append(f"#{sid} - {reason}")
                for sid, (_, _, up) in offsets.items():
                    if ref.airborne and not minimum <= ref.alt + up <= 120:
                        problems.append(f"#{sid} needs a height between {minimum:g} and 120 m above home")
            route = r.get("route")
            if route is not None:
                issue = validate_route(self.sim, ids, leader, r["kind"], route)
                if issue:
                    problems.append(issue)
            params = r.get("params", {})
            join = None if problems else b.preview(r["kind"], params, leader, followers, offsets)
            if join:
                problems = join["problems"]
            if problems or op == "beh_check":
                return {"started": False, "problems": problems, "join": join}

            def remember(result):
                if result["started"] and (run := b.runs.get(result["id"])):
                    run.layout = {"shape": r.get("shape"), "spacing": float(r.get("spacing") or 8)}
                return result
            if route is None:
                return remember(await b.start(r["kind"], params, leader, followers, offsets))
            ctrl = self.sim.ctrl
            result = await b.start(r["kind"], dict(params, turn_with="north (fixed)"), leader, followers, offsets)
            remember(result)
            if result["started"]:
                run = b.runs[result["id"]]
                if (ctrl is not self.sim.ctrl or run.dropped or
                        validate_route(self.sim, ids, leader, r["kind"], route)):
                    await b.stop(run.id)
                    return {"started": False, "problems": ["Simulation changed. Check again."]}
                ctrl["routes"][run.id] = FastRoute(run, ctrl["copters"][leader], route)
            return result
        if op == "beh_continue":
            run = b.runs.get(r["run"])
            if run is None or run.state != "running" or not isinstance(run.behavior, Formation):
                raise ValueError("This formation is not running")
            return run.behavior.form_up(run)
        if op == "beh_shape":
            run = b.runs.get(r["run"])          # "id" is the message's own id, echoed in the reply
            if run is None or run.state != "running" or not isinstance(run.behavior, Formation):
                raise ValueError("Shapes can be changed in a running ground-driven formation")
            return run.behavior.change_shape(run, r["shape"], commit=r.get("preview") is not True)
        if op == "beh_stop":
            return await b.stop(r["id"])
        if op == "capture_offsets":
            return self.capture_offsets(_int(r.get("leader")), [int(x) for x in r.get("followers", [])],
                                        bool(r.get("north", False)))
        m = self.sim
        if op == "sim_start":
            return await m.start(r.get("engine", "fast"), int(r.get("count", 5)), int(r.get("groups", 1)),
                                 float(r.get("speedup", 1)), float(r.get("lat", -35.3632)), float(r.get("lon", 149.1652)),
                                 bool(r.get("dual", False)), r.get("homes"))
        if op == "sim_stop":
            return await m.stop()
        if op == "sim_reset":
            return await m.reset()
        if op == "sim_speed":
            return await m.set_speed(float(r["speedup"]))
        if op == "sitl_path":
            m.set_sitl_path(r.get("path", ""))
            return m.status()
        if op == "sitl_download":
            return await m.download_sitl(r.get("url"))
        if op == "quit":
            if self.on_quit:
                asyncio.get_running_loop().call_later(0.3, self.on_quit)
            return {}
        raise ValueError(f"Unknown op {op}")

    def capture_offsets(self, leader: int | None, followers: list[int], north: bool) -> dict:
        """Followers' current places relative to the leader as (right, forward, up) slots:
        Mission Planner's "Update Pos" button."""
        L = self.core.vehicles.get(leader) if leader is not None else None
        if L is None or L.lat is None:
            raise ValueError("The leader has no position yet")
        f = LocalFrame(L.lat, L.lon)
        h = 0.0 if north else math.radians(L.heading)
        out = {}
        for s in followers:
            v = self.core.vehicles.get(s)
            if v is None or v.lat is None or s == leader:
                continue
            east, north_m = f.to_xy(v.lat, v.lon)
            fwd = north_m * math.cos(h) + east * math.sin(h)
            right = -north_m * math.sin(h) + east * math.cos(h)
            out[s] = [round(right, 1), round(fwd, 1), round(v.alt - L.alt, 1)]
        return {"offsets": out}


def _int(x):
    return None if x in (None, "") else int(x)
