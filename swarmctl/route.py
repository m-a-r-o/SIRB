"""Waypoint flights: the leader flies a route in AUTO, the followers hold formation round it, and at the
end everyone lands one at a time at their own launch spot.

Only the leader has a mission. Followers fly in GUIDED, steered by the formation in behaviors/, so SIRB
sends them the leader's camera commands itself when the whole swarm takes photos.

The order is always: take off to separate heights, form up over the launch area, move to the first point,
fly the route, hold at the last point, land one at a time. If the leader is lost or the pilot takes it, the
followers stop and hover, and wait to be told to land.
"""
from __future__ import annotations

import asyncio
import math
import time
import uuid

from shapely.geometry import LineString, Polygon

from . import commands as cmds
from . import photos as photos_
from . import planner as P
from .geo import LocalFrame, bearing_deg, distance_m
from .survey import batteries, command_item, flight_time
from .vehicle import AUTO, GUIDED, LAND, RTL

NAME = "Waypoints"
FORMATION = "Formation (ground-driven)"
LAYER_M = 4.0               # height between drones while they form up
CLEAR_M = 4.0               # a landing drone keeps this far, sideways, from any that still hover
CLIMB_CLEAR_M = 2.8         # and this far from any straight above it as it climbs out
LOWEST, HIGHEST = 5.0, 120.0
MIN_SLOT_M = 3.0
MAX_POINTS = 200
# what "Whole swarm" repeats on the followers: the camera, and the gimbal it hangs on
FOLLOWER_COMMANDS = photos_.CAMERA_COMMANDS | {1000, 205}
NOT_IN_ROUTE = {20: "return to launch", 21: "land", 22: "take off", 94: "place a payload"}


# --------------------------------------------------------------------------- planning
def turned(offset, heading: float) -> tuple[float, float, float]:
    """A slot (right, forward, up) as (east, north, up) for a formation facing `heading`."""
    right, fwd, up = offset
    h = math.radians(heading)
    return fwd * math.sin(h) + right * math.cos(h), fwd * math.cos(h) - right * math.sin(h), up


def forming_heights(slots: dict[int, float]) -> dict[int, float]:
    """A separate height for each drone while the formation comes together: in the order they will be stacked,
    at least LAYER_M apart, never below their final height."""
    out, last = {}, -math.inf
    for s in sorted(slots, key=lambda s: (slots[s], s)):
        last = out[s] = max(slots[s], last + LAYER_M)
    return out


def clear_to_land(s: int, at: dict[int, tuple], homes: dict[int, tuple]) -> bool:
    """Can this hovering drone climb out and come down at its launch spot without passing another one?
    Positions are (east, north, up)."""
    x, y, z = at[s]
    return all(not (oz >= z - 0.5 and math.dist((x, y), (ox, oy)) < CLIMB_CLEAR_M) and
               math.dist(homes[s], (ox, oy)) >= CLEAR_M for o, (ox, oy, oz) in at.items() if o != s)


def next_to_land(ours, others: dict[int, tuple], homes, leader: int | None) -> int | None:
    """The next of our drones to bring home: the highest one with a clear way, the leader last."""
    at = {**others, **ours}
    ready = [s for s in ours if (s != leader or len(ours) == 1) and clear_to_land(s, at, homes)]
    return max(ready, key=lambda s: (at[s][2], -s)) if ready else None


def landing_order(at, homes, leader) -> list[int] | None:
    at, out = dict(at), []
    while at:
        s = next_to_land(at, {}, homes, leader)
        if s is None:
            return None
        out.append(s)
        del at[s]
    return out


def plan_route_layer(*, mission, kind: str, area, nofly, drones: list[P.DroneInfo], name: str = "",
                     nofly_margin: float = 8.0) -> P.Layer:
    v = mission.values()
    pts = [dict(p) for p in (v["points"] or [])]
    if len(pts) < 2:
        raise ValueError("Click at least two points on the map")
    if len(pts) > MAX_POINTS:
        raise ValueError(f"A route can have up to {MAX_POINTS} points")
    leader, followers = drones[0], drones[1:]
    offsets = {int(k): tuple(float(x) for x in o) for k, o in (v["offsets"] or {}).items()}
    if missing := [d.sysid for d in followers if len(offsets.get(d.sysid, ())) != 3]:
        raise ValueError(f"Drone {missing[0]} has no place in the formation")
    frame = LocalFrame(float(pts[0]["lat"]), float(pts[0]["lon"]))
    for n, p in enumerate(pts, 1):
        p["lat"], p["lon"] = float(p["lat"]), float(p["lon"])
        p["alt"] = float(p.get("alt") or v["altitude"])
        p["speed"] = float(p.get("speed") or v["speed"])
        p["wait"] = float(p.get("wait") or 0)
        if not 0.5 <= p["speed"] <= 15:
            raise ValueError(f"Point {n}: the speed must be 0.5 to 15 m/s")
        if not 0 <= p["wait"] <= 3600:
            raise ValueError(f"Point {n}: the wait must be 0 to 3600 s")
        if n > 1 and math.dist(frame.to_xy(p["lat"], p["lon"]), frame.to_xy(pts[n - 2]["lat"], pts[n - 2]["lon"])) < 1 \
                and abs(p["alt"] - pts[n - 2]["alt"]) < 1:
            raise ValueError(f"Points {n - 1} and {n} are in the same place")
    xy = [frame.to_xy(p["lat"], p["lon"]) for p in pts]
    heading = next((bearing_deg(a["lat"], a["lon"], b["lat"], b["lon"]) for a, b in zip(pts, pts[1:])
                    if distance_m(a["lat"], a["lon"], b["lat"], b["lon"]) >= 1), 0.0)
    slot = {leader.sysid: (0.0, 0.0, 0.0), **{d.sysid: turned(offsets[d.sysid], heading) for d in followers}}
    ids = [d.sysid for d in drones]
    who = lambda s: "the leader" if s == leader.sysid else f"Drone {s}"
    for i, a in enumerate(ids):
        for b in ids[i + 1:]:
            if math.dist(slot[a], slot[b]) < MIN_SLOT_M:
                raise ValueError(f"{who(a)[0].upper() + who(a)[1:]} and {who(b)} are less than {MIN_SLOT_M:.0f} m apart in the formation")
    for n, p in enumerate(pts, 1):
        for s in ids:
            h = p["alt"] + slot[s][2]
            if not LOWEST <= h <= HIGHEST:
                raise ValueError(f"Point {n} puts {who(s)} at {h:g} m. Heights must be {LOWEST:g} to {HIGHEST:g} m")
    heights = forming_heights({s: pts[0]["alt"] + slot[s][2] for s in ids})
    if max(heights.values()) > HIGHEST:
        raise ValueError(f"The first point is too high: drones form up {LAYER_M:g} m apart, which would reach "
                         f"{max(heights.values()):g} m")

    homes = {d.sysid: frame.to_xy(*d.home) for d in drones}
    raw = [Polygon([frame.to_xy(*c) for c in z]).buffer(0) for z in nofly if len(z) >= 3]
    zones = [z.buffer(nofly_margin) for z in raw]
    reach = max((math.hypot(*slot[s][:2]) for s in ids), default=0)
    # the whole formation goes round zones on its way to the first point
    approach = P.Router([z.buffer(reach) for z in zones]).route(homes[leader.sysid], xy[0]) if zones else []
    legs = [homes[leader.sysid], *approach, *xy]
    first = len(legs) - len(xy)
    for i, (a, b) in enumerate(zip(legs, legs[1:])):
        for s in ids:
            line = LineString([(a[0] + slot[s][0], a[1] + slot[s][1]), (b[0] + slot[s][0], b[1] + slot[s][1])])
            if any(z.buffer(-0.5).intersects(line) for z in zones):
                leg = f"from point {i - first + 1} to {i - first + 2}" if i >= first else "to the first point"
                raise ValueError(f"The way {leg} takes {who(s)} into a no-fly zone")
    end = {s: (xy[-1][0] + slot[s][0], xy[-1][1] + slot[s][1], pts[-1]["alt"] + slot[s][2]) for s in ids}
    order = landing_order(end, homes, leader.sysid)
    if order is None:
        raise ValueError("The route ends over the launch spots, where drones could not come down past each other. "
                         "Move the last point further away")

    items = route_items(pts)
    L = P.Layer(id=uuid.uuid4().hex[:8], name=name or mission.title(kind, drones), kind="route", mission_type=NAME,
                params={**v, "points": pts, "offsets": {str(s): list(o) for s, o in offsets.items() if s in ids}},
                area=[], nofly=nofly, drones=ids, heading=heading)
    L.missions = {leader.sysid: items, **{d.sysid: [] for d in followers}}
    # where each drone goes, for the map and the separation check
    path = [(*leader.home, 0.0), (*leader.home, heights[leader.sysid]), *((*frame.to_ll(*p), heights[leader.sysid]) for p in approach)]
    route3d = P.path_of(items, (pts[0]["lat"], pts[0]["lon"]))[1:]
    paths, top = {}, max(e[2] for e in end.values()) + 5
    back = {}
    for d in drones:
        s, (dx, dy, dz) = d.sysid, slot[d.sysid]
        moved = lambda lat, lon: frame.to_ll(*(q + w for q, w in zip(frame.to_xy(lat, lon), (dx, dy))))
        go = [(*d.home, 0.0), (*d.home, heights[s])] + [(*moved(a, b), heights[s]) for a, b, _ in path[1:]] + \
             [(*moved(pts[0]["lat"], pts[0]["lon"]), heights[s])]
        fly = [(*moved(a, b), z + dz) for a, b, z in route3d]
        home = P.Router(zones).route(end[s][:2], homes[s]) if zones else []
        back[s] = [(*fly[-1][:2], fly[-1][2]), (*fly[-1][:2], top), *((*frame.to_ll(*q), top) for q in home), (*d.home, top), (*d.home, 0.0)]
        paths[s] = go + fly + back[s][1:]
    mean = sum(p["speed"] for p in pts) / len(pts)
    waits = sum(p["wait"] for p in pts) + sum(i.p1 for i in items if i.command in (19,) or (i.command == 93 and i.kind == "command" and i.p1 > 0))
    out_s = 0.0
    for a, b, p in zip(route3d, route3d[1:], pts[1:] + [pts[-1]] * len(route3d)):
        out_s += flight_time([a, b], p["speed"])[0]
    form_s = max(flight_time(paths[s][:len(path) + 1], mean)[0] for s in ids) + 5 * bool(followers)
    t, elapsed = {}, form_s + out_s + waits
    for s in order:
        elapsed += flight_time(back[s], v["speed"])[0]
        t[s] = elapsed
    count = photo_count(items, route3d)
    for d in drones:
        s = d.sysid
        L.stats[s] = {"lanes": len(pts), "length_m": round(flight_time(paths[s], 5)[1]), "est_time_s": round(t[s]),
                      "photos": count if s == leader.sysid or v["photos_by"] == "swarm" else 0,
                      "batteries": batteries(t[s], d.profile, v["battery_min"])}
    L.info = {"leader": leader.sysid, "heights": {str(s): h for s, h in heights.items()}, "points": len(pts),
              "approach": [list(frame.to_ll(*p)) for p in approach], "slots": {str(s): list(o) for s, o in slot.items()},
              "paths": {str(s): [list(q) for q in p] for s, p in paths.items()}, "landing_order": order,
              "photos": sum(st["photos"] for st in L.stats.values()), "batteries": len(ids),
              "route_m": round(flight_time([q for q in route3d], 5)[1])}
    if tired := [s for s in ids if L.stats[s]["batteries"] > 1]:
        L.warnings.append(f"Drone{'s' if len(tired) > 1 else ''} {', '.join(map(str, tired))} can't finish on one battery: "
                          "shorten the route or fly faster. Landing one at a time is included")
    if v["photos_by"] == "swarm" and any(i.command in (112, 114) for i in items):
        L.warnings.append("Followers do not wait for the leader's delay conditions: their photos start earlier")
    if any(i.kind == "command" and i.command in P.PLACES for i in items) and zones:
        L.warnings.append("Extra flying commands are not checked against no-fly zones between points")
    return L


def route_items(pts: list[dict]) -> list[P.MissionItem]:
    """The leader's mission. It starts in the air at the first point and ends by holding at the last."""
    out, first_of, jumps = [], {}, []
    for n, p in enumerate(pts, 1):
        # a point's speed is for the way to it. Item 1 has to be a place: a drone told to start at a command
        # like a speed change moves on to the next place, and that start could not be confirmed.
        if n == 2 or n > 2 and p["speed"] != pts[n - 2]["speed"]:
            out.append(P.items.speed(p["speed"]))
        first_of[n] = len(out) + 1
        out.append(P.items.waypoint((p["lat"], p["lon"]), p["alt"], lane=n - 1, kind="route"))
        for a in p.get("actions") or []:
            it = command_item(a)
            if it.command in NOT_IN_ROUTE:
                raise ValueError(f"Point {n}: the leader can't {NOT_IN_ROUTE[it.command]} during a route. SIRB takes off and lands the swarm")
            if it.command == 177:
                jumps.append((n, it))
            out.append(it)
        if p["wait"]:
            out.append(P.MissionItem(93, p1=p["wait"], p2=0, p3=0, p4=0, frame=P.FRAME_MISSION, kind="wait"))
    for n, it in jumps:
        if int(it.p1) not in first_of:
            raise ValueError(f"Point {n}: there is no point {it.p1:g} to go back to")
        if it.p2 < 0:
            raise ValueError(f"Point {n}: repeating for ever would never land. Choose a number of times")
        it.p1 = first_of[int(it.p1)]
    used = {i.command for i in out}
    if photos_.PHOTO_DIST in used:
        out.append(P.items.camera_trigger(0))
    if photos_.PHOTO_TIME in used:
        out.append(P.MissionItem(photos_.PHOTO_TIME_STOP, frame=P.FRAME_MISSION, kind="camera"))
    out.append(P.MissionItem(17, pts[-1]["lat"], pts[-1]["lon"], pts[-1]["alt"], kind="hold"))
    return out


def photo_count(items, route3d) -> int:
    """About how many photos one drone takes along the route."""
    n, every, timed, speed, prev = 0.0, 0.0, 0.0, 1.0, None
    for it in items:
        if it.command == photos_.SPEED and it.p1 in (0, 1):
            speed = max(it.p2, 0.1)
        elif it.command == 203 and it.lat == 1:
            n += 1
        elif it.command == photos_.PHOTO_DIST:
            every, n = it.p1, n + (it.p3 == 1)
        elif it.command == photos_.PHOTO_TIME:
            if it.p3 or not it.p2:
                n += max(it.p3, 1)
            else:
                timed, n = it.p2, n + 1
        elif it.command == photos_.PHOTO_TIME_STOP:
            timed = 0.0
        elif it.command == 93 and timed and it.p1 > 0:
            n += it.p1 / timed
        elif it.command in P.PLACES:
            if prev:
                d = distance_m(prev.lat, prev.lon, it.lat, it.lon)
                n += (d / every if every else 0) + (d / speed / timed if timed else 0)
            prev = it
    return int(n + 1e-6)


def passed(items, a: int, b: int) -> list:
    """The items run between the mission reporting item `a` and then item `b` (numbered from 1), following
    repeats. ArduPilot reports the flying command it is on, so camera commands show up as a skip."""
    out, i = [], a + 1
    for _ in range(2 * len(items) + 2):
        if i == b or not 1 <= i <= len(items):
            break
        it = items[i - 1]
        if it.command in (177, 601):
            ahead = next((n for n in range(i + 1, len(items) + 1) if cmds.is_nav(items[n - 1].command)), None)
            if ahead != b:                     # it went back instead of on
                i = int(it.p1) if it.command == 177 else \
                    next((n for n, t in enumerate(items, 1) if t.command == 600 and t.p1 == it.p1), b)
                continue
        out.append(it)
        i += 1
    return out


# --------------------------------------------------------------------------- flying
class Halt(Exception):
    """The route can't go on. The swarm hovers and waits to be told to land."""


class RouteRun:
    def __init__(self, L: P.Layer):
        self.L = L
        self.leader = L.info["leader"]
        self.phase, self.note = "taking off", ""
        self.behavior = None                    # the formation, while one runs
        self.job: asyncio.Task | None = None
        self.sent_photos = False                # followers' cameras are running
        self.recalled = False

    def status(self) -> dict:
        return {"phase": self.phase, "note": self.note, "behavior": self.behavior,
                "can_land": self.phase == "waiting for you"}


class Routes:
    """Flies Waypoints plans. TaskEngine hands them over at launch."""

    def __init__(self, core, safety, tasks, behaviors, flight):
        self.core, self.safety, self.tasks, self.beh, self.flight = core, safety, tasks, behaviors, flight
        self.runs: dict[str, RouteRun] = {}
        tasks.flyers[NAME] = self
        safety.hooks_recall.append(self._on_recall)

    def status(self) -> dict:
        out = {}
        for k, r in self.runs.items():
            out[k] = st = {**r.status(), "can_continue": False}
            if why := self._frozen(r):
                st.update(note=f"followers are holding their places around the leader: {why}", can_continue=True)
        return out

    def _frozen(self, R) -> str:
        """Why the followers stopped on their way into formation, or "" while nothing is stuck."""
        run = self.beh.runs.get(R.behavior) if R.behavior else None
        if run is None or run.state != "running" or not getattr(run.behavior, "forming", False):
            return ""
        c = run.behavior.change
        return (c.reason or "no safe path") if c.state == "frozen" else ""

    def carry_on(self, layer_id: str) -> dict:
        """Continue flying into formation, from where the followers are holding now."""
        R = self.runs.get(layer_id)
        if R is None or not self._frozen(R):
            raise ValueError("The swarm is not waiting to form up")
        run = self.beh.runs[R.behavior]
        res = run.behavior.form_up(run)
        if not res.get("started"):
            raise ValueError("; ".join(res.get("problems") or ["There is no safe path yet"]))
        return {"started": True}

    def owns(self, layer_id: str) -> bool:
        return layer_id in self.runs

    def camera_items(self, L, s) -> tuple[list, bool]:
        """(items this drone's camera has to carry out, is it a follower)."""
        items = L.missions.get(L.info["leader"], [])
        if s == L.info["leader"]:
            return items, False
        return ([i for i in items if i.command in FOLLOWER_COMMANDS or i.command == photos_.SPEED]
                if L.params.get("photos_by") == "swarm" else []), True

    # ------------------------------------------------------------ start and end
    def launch_problem(self, L) -> str:
        if L.info["leader"] not in L.drones:
            return "The leader was moved to another plan. Make this plan again"
        for s in L.drones:
            v = self.core.vehicles[s]
            if not v.grounded:
                return f"Drone {s} is in the air: a waypoint flight starts from the ground"
            planned = L.info["paths"][str(s)][0]
            if v.home and distance_m(v.home[0], v.home[1], planned[0], planned[1]) > 3 or \
                    distance_m(v.lat, v.lon, planned[0], planned[1]) > 5:
                return f"Drone {s} has moved since this was planned. Make the plan again"
        return ""

    def start(self, L):
        R = self.runs[L.id] = RouteRun(L)
        for s in L.drones:
            v = self.core.vehicles[s]
            v.task, v.task_state, v.excluded, v.took_off = L.id, "forming up", "", False
        R.job = asyncio.create_task(self._run(R, self._fly(R)))

    def land(self, layer_id: str) -> dict:
        """Bring the swarm home one at a time after the route stopped early."""
        R = self.runs.get(layer_id)
        if R is None or R.phase != "waiting for you":
            raise ValueError("This route is not waiting to land")
        R.job = asyncio.create_task(self._run(R, self._land(R)))
        return {}

    def forget(self, ids: set[int]):
        """The drones are being removed: end their waypoint flights without commanding anything."""
        for k, R in list(self.runs.items()):
            if ids & set(R.L.drones):
                if R.job:
                    R.job.cancel()
                del self.runs[k]

    async def _run(self, R, steps):
        L = R.L
        try:
            await steps
            self._finish(R)
        except asyncio.CancelledError:
            raise
        except Halt as e:
            await self._halt(R, str(e))
        except Exception as e:                  # never leave the swarm following with nobody watching
            self.core.event("error", f"'{L.name}': {type(e).__name__}: {e}")
            await self._halt(R, f"stopped by an error: {e}")

    def _finish(self, R):
        L = R.L
        self.runs.pop(L.id, None)
        for s in L.drones:
            v = self.core.vehicles.get(s)
            if v and v.task == L.id:
                v.task, v.sirb_photos = None, False
                v.task_state = "" if v.excluded else "landed"
        L.status = "done"
        self.tasks._changed()
        self.core.event("info", f"Plan '{L.name}' finished")

    async def _halt(self, R, why: str):
        """Stop where we are: followers hover in GUIDED, the leader holds if it is still ours."""
        await self._stop_formation(R, why)
        await self._follower_photos_off(R)
        v = self.core.vehicles.get(R.leader)
        if v and v.airborne and v.connected and not v.excluded and not v.paused and v.mode == AUTO:
            if await self.core.set_mode(R.leader, GUIDED, emergency=True):
                self.core.goto(R.leader, v.lat, v.lon, v.alt)
        if not self._flying(R):
            self._finish(R)
            return
        for s in self._flying(R):
            self.core.vehicles[s].task_state = "hovering"
        R.phase, R.note = "waiting for you", why
        self.core.event("warn", f"'{R.L.name}' stopped: {why}. The drones are hovering. Choose Land the swarm when ready")
        R.job = asyncio.create_task(self._until_down(R))

    async def _until_down(self, R):
        """While waiting: if everyone is landed some other way, close the plan."""
        while self._flying(R) or any(self.core.vehicles[s].armed for s in self._mine(R)):
            await asyncio.sleep(0.5)
        self._finish(R)

    def _on_recall(self, ids):
        for R in list(self.runs.values()):
            if R.leader in ids and not R.recalled:
                R.recalled = True
                if R.job:
                    R.job.cancel()
                R.job = asyncio.create_task(self._run(R, self._recalled(R)))

    async def _recalled(self, R):
        """RTL or Land was pressed for the leader: the formation ends. Followers that were not sent home hover."""
        R.phase, R.note = "going home", ""
        await self._stop_formation(R, "the leader was sent home")
        await self._follower_photos_off(R)
        left = [s for s in self._flying(R) if self.core.vehicles[s].mode not in (RTL, LAND)]
        if left:
            raise Halt("the leader was sent home")
        await self._until_landed(R, self._mine(R), 900)

    # ------------------------------------------------------------ helpers
    def _mine(self, R) -> list[int]:
        out = []
        for s in R.L.drones:
            v = self.core.vehicles.get(s)
            if v and v.task == R.L.id and not v.excluded:
                out.append(s)
        return out

    def _flying(self, R) -> list[int]:
        return [s for s in self._mine(R) if self.core.vehicles[s].airborne]

    def _set(self, R, phase):
        R.phase, R.note = phase, ""
        self.core.event("info", f"'{R.L.name}': {phase}")

    async def _stop_formation(self, R, why):
        if R.behavior and (run := self.beh.runs.get(R.behavior)) and run.state in ("starting", "running", "holding"):
            await self.beh.stop(R.behavior, why)
        R.behavior = None

    async def _until_landed(self, R, ids, timeout):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            if all((v := self.core.vehicles[s]).excluded or (v.grounded and not v.armed) for s in ids):
                return
            await asyncio.sleep(0.5)

    async def _steer(self, R, s, lat, lon, alt, timeout, tol=1.2) -> bool:
        """Fly one of our drones to a point in GUIDED. Waits out a pause. False if it is no longer ours."""
        v, left, sent = self.core.vehicles[s], float(timeout), 0.0
        while left > 0:
            if v.excluded or v.task != R.L.id or v.grounded or v.mode in (RTL, LAND):
                return False
            if not v.paused:
                if v.mode != GUIDED and v.connected and not await self.core.set_mode(s, GUIDED):
                    return False
                if time.monotonic() - sent > 1.5:
                    self.core.goto(s, lat, lon, alt)
                    sent = time.monotonic()
                if v.connected and distance_m(v.lat, v.lon, lat, lon) < tol and abs(v.alt - alt) < tol:
                    return True
                left -= 0.25
            await asyncio.sleep(0.25)
        return False

    # ------------------------------------------------------------ the flight
    async def _fly(self, R):
        await self._take_off(R)
        if len(self._mine(R)) > 1:
            await self._form_up(R)
        else:
            await self._approach(R, None)
        await self._route(R)
        await self._land(R)

    async def _take_off(self, R):
        R.phase = "taking off"
        L, o = R.L, R.L.launch or P.launch_options(None)
        heights = {int(s): h for s, h in L.info["heights"].items()}

        async def one(k, s):
            wait = (k // o["wave_size"]) * o["wave_gap_s"] if o["takeoff"] == "waves" else k * o["gap_s"]
            await asyncio.sleep(wait)
            v = self.core.vehicles[s]
            while v.paused:
                await asyncio.sleep(0.5)
            res = await self.flight.takeoff({"type": "drones", "ids": [s]}, heights[s])
            why = res["result"].get(s) or res["skipped"].get(s)
            if why != "ok":
                return s, why
            end = time.monotonic() + 30 + heights[s]
            while time.monotonic() < end:
                if v.excluded or v.mode != GUIDED and not v.paused:
                    return s, v.excluded or f"changed to {v.mode_name}"
                if v.paused:
                    end += 0.25
                elif v.flight_state == "Flying" and abs(v.alt - heights[s]) < 1.0:
                    return s, "ok"
                await asyncio.sleep(0.25)
            # resumed after a pause during the climb: finish it as a move
            return s, "ok" if await self._steer(R, s, v.lat, v.lon, heights[s], 60) else "did not reach its height"
        # everyone finishes climbing even if one fails, so nobody is left half way
        for s, why in await asyncio.gather(*(one(k, s) for k, s in enumerate(L.drones))):
            if why != "ok":
                raise Halt(f"Drone {s} did not take off ({why})")

    async def _form_up(self, R):
        self._set(R, "forming up")
        L = R.L
        heights = {int(s): h for s, h in L.info["heights"].items()}
        slots = {int(s): o for s, o in L.info["slots"].items()}
        ids = [s for s in self._mine(R) if s != R.leader]
        flat = {s: (slots[s][0], slots[s][1], heights[s] - heights[R.leader]) for s in ids}
        top = max(i.p2 for i in L.missions[R.leader] if i.command == photos_.SPEED and i.p1 in (0, 1))
        res = await self.beh.start(FORMATION, {"leader_speed": min(15.0, max(top, 1.0)), "turn_with": "north (fixed)"},
                                   R.leader, ids, flat)
        if not res.get("started"):
            raise Halt("; ".join(res.get("problems") or ["the formation did not start"]))
        R.behavior = res["id"]
        run = self.beh.runs[R.behavior]
        run.mission = L.id                      # its shape belongs to this plan
        for s in ids:
            self.core.vehicles[s].task_state = "in formation"
        await self._in_place(R, run)
        await self._approach(R, run)
        # everyone is over their slot: now come together in height
        first = L.params["points"][0]
        for s in ids:
            run.offsets[s] = tuple(slots[s])
        run.altitude_revision += 1
        if not await self._steer(R, R.leader, first["lat"], first["lon"], first["alt"], 90):
            raise Halt("the leader did not reach the first point")
        await self._in_place(R, run)

    async def _approach(self, R, run):
        """The leader goes to the first point at its forming-up height, with the followers in tow."""
        L = R.L
        first, high = L.params["points"][0], L.info["heights"][str(R.leader)]
        for lat, lon in [*L.info["approach"], (first["lat"], first["lon"])]:
            v = self.core.vehicles[R.leader]
            secs = 30 + 3 * distance_m(v.lat, v.lon, lat, lon)
            if not await self._steer(R, R.leader, lat, lon, high, secs):
                raise Halt("the leader did not reach the first point")
            self._check_formation(R)
        if run:
            await self._in_place(R, run)

    async def _in_place(self, R, run, tol=1.5, timeout=90):
        """Wait until every follower has finished forming up and been in its slot for 2 s."""
        good, left = 0, timeout / 0.25
        while left > 0:
            self._check_formation(R)
            if not self._frozen(R) and not any(self.core.vehicles[s].paused for s in run.member_ids if s not in run.dropped):
                left -= 1
                errs = [f["error_m"] for f in run.status()["followers"] if f["state"] == "following"]
                there = errs and not getattr(run.behavior, "forming", False)
                good = good + 1 if there and all(e is not None and e < tol for e in errs) else 0
                if good >= 8 or not errs:
                    return
            await asyncio.sleep(0.25)
        raise Halt("the followers did not reach their places")

    def _check_formation(self, R):
        v = self.core.vehicles[R.leader]
        if v.excluded:
            raise Halt(f"the leader left the plan ({v.excluded})")
        if R.behavior and (run := self.beh.runs[R.behavior]).state in ("stopped", "failed"):
            R.behavior = None
            if run.reason != "no followers left":        # they were all taken over: the leader can go on
                raise Halt(run.reason)

    async def _route(self, R):
        L, c, s = R.L, self.core, R.leader
        v, items = c.vehicles[s], L.missions[s]
        while v.paused:
            await asyncio.sleep(0.25)
        self._check_formation(R)
        await c.set_rate(s, 42, 10.0)            # its place in the mission, for the followers' cameras
        if not await c.set_current(s, 1):
            raise Halt("the leader did not go to the start of its mission")
        if not await c.set_mode(s, AUTO):
            raise Halt("the leader would not enter AUTO")
        if await c.command(s, 300, 0, 0) != 0:   # MAV_CMD_MISSION_START
            raise Halt("the leader refused to start its mission")
        self._set(R, "flying the route")
        v.task_state = "executing"
        swarm = L.params.get("photos_by") == "swarm"
        seq, on, hold, lost = 1, {"dist": 0.0, "time": None}, len(items), None
        halted: set[int] = set()                 # followers whose photos are off because they are paused
        while True:
            await asyncio.sleep(0.05)
            self._check_formation(R)
            if v.connected:
                lost = None
            else:
                lost = lost or time.monotonic()
                if time.monotonic() - lost > 10:
                    raise Halt("no link to the leader for 10 s. It carries on with its route and holds at the end")
                continue
            if v.mode == AUTO and v.mission_seq != seq and v.mission_seq > 0:
                ran, seq = passed(items, seq, v.mission_seq), v.mission_seq
                if swarm:
                    todo = [i for i in ran if i.command in FOLLOWER_COMMANDS]
                    await self._send_followers(R, todo, on)
            if swarm:
                await self._follow_pause(R, on, halted)
            if seq == hold and v.mode == AUTO and v.groundspeed < 1.0 and \
                    distance_m(v.lat, v.lon, items[-1].lat, items[-1].lon) < 3:
                break
        await self._follower_photos_off(R)
        self._set(R, "holding")

    # ------------------------------------------------------------ followers' cameras
    def _shooters(self, R) -> list[int]:
        run = self.beh.runs.get(R.behavior) if R.behavior else None
        return [s for s in run.member_ids if s not in run.dropped and self.core.vehicles[s].connected] if run else []

    async def _send_followers(self, R, todo, on):
        for it in todo:
            if it.command == photos_.PHOTO_DIST:
                on["dist"] = it.p1
            elif it.command == photos_.PHOTO_TIME and it.p2 and it.p3 != 1:
                on["time"] = (it.p1, it.p2, it.p3, it.p4)
            elif it.command == photos_.PHOTO_TIME_STOP:
                on["time"] = None
            ids = [s for s in self._shooters(R) if not self.core.vehicles[s].paused]
            for s in ids:
                self.core.vehicles[s].sirb_photos = bool(on["dist"] or on["time"])
            res = await asyncio.gather(*(self.core.command(s, it.command, it.p1, it.p2, it.p3, it.p4, it.lat, it.lon, it.alt)
                                         for s in ids))
            for s, r in zip(ids, res):
                if r != 0:
                    self.core.event("warn", f"{cmds.label(it.command)} was not confirmed on this follower", s)

    async def _follow_pause(self, R, on, halted):
        """A paused follower's camera stops with it and starts again when it moves on. So does every
        follower's when the leader is paused."""
        if not (on["dist"] or on["time"]):
            halted.clear()
            return
        waiting = self.core.vehicles[R.leader].paused
        for s in self._shooters(R):
            v = self.core.vehicles[s]
            if (v.paused or waiting) and s not in halted:
                if math.hypot(v.vx, v.vy) < photos_.STOPPED_MPS:
                    halted.add(s)
                    await self._camera_off(s)
            elif s in halted and not v.paused and not waiting:
                halted.discard(s)
                v.sirb_photos = True
                cmd = (photos_.PHOTO_TIME, *on["time"]) if on["time"] else (photos_.PHOTO_DIST, on["dist"], 0, 1)
                if await self.core.command(s, *cmd) != 0:
                    self.core.event("warn", "The camera did not confirm that photos are back on", s)

    async def _camera_off(self, s):
        a = await self.core.command(s, photos_.PHOTO_DIST, 0, 0, 0)
        b = await self.core.command(s, photos_.PHOTO_TIME_STOP, 0)
        self.core.vehicles[s].sirb_photos = False
        if a != 0 or b != 0:
            self.core.event("warn", "Photos may still be running: the camera did not confirm the stop", s)

    async def _follower_photos_off(self, R):
        await asyncio.gather(*(self._camera_off(s) for s in R.L.drones if s != R.leader
                               and (v := self.core.vehicles.get(s)) and v.sirb_photos and v.connected))

    # ------------------------------------------------------------ landing
    async def _land(self, R):
        """One at a time: climb above the others, fly home, come down, wait for the motors to stop."""
        self._set(R, "landing")
        await self._stop_formation(R, "landing one at a time")
        L, stuck = R.L, 0
        zones = []
        ref = L.info["paths"][str(L.drones[0])][0]
        f = LocalFrame(ref[0], ref[1])
        for z in L.nofly:
            if len(z) >= 3:
                zones.append(Polygon([f.to_xy(*p) for p in z]).buffer(0).buffer(8.0))
        router = P.Router(zones)
        skipped: set[int] = set()
        for s in self._mine(R):
            if s != R.leader:
                self.core.vehicles[s].task_state = "waiting to land"
        while True:
            left = [s for s in self._flying(R) if s not in skipped]
            up = [s for s in left if self.core.vehicles[s].mode not in (RTL, LAND)]
            if not left:
                break
            if not up:                           # already on their way down
                await asyncio.sleep(0.5)
                continue
            if any(self.core.vehicles[s].paused for s in up):
                await asyncio.sleep(0.5)
                continue
            for s in up:
                v = self.core.vehicles[s]
                if not v.connected:
                    stuck += 1
            if stuck > 40 * max(1, len(up)):     # about 20 s with no link
                skipped |= {s for s in up if not self.core.vehicles[s].connected}
                stuck = 0
            # everyone in the air counts as an obstacle, ours or not
            air = {s: (*f.to_xy(v.lat, v.lon), v.alt) for s in L.drones
                   if (v := self.core.vehicles.get(s)) and v.airborne and v.lat is not None}
            homes = {s: f.to_xy(*L.info["paths"][str(s)][0][:2]) for s in L.drones}
            go = {s: air[s] for s in up if self.core.vehicles[s].connected and s in air}
            others = {s: a for s, a in air.items() if s not in go}
            s = next_to_land(go, others, homes, R.leader)
            if s is None:
                if not go:
                    await asyncio.sleep(0.5)
                    continue
                raise Halt("the drones are too close to a launch spot to land past each other. Move them apart on the map")
            v = self.core.vehicles[s]
            v.task_state = "landing"
            top = min(HIGHEST + 5, max(a[2] for a in air.values()) + 5) if len(air) > 1 else max(v.alt, 10.0)
            here, home = f.to_xy(v.lat, v.lon), homes[s]
            stops = [here, *router.route(here, home), home]
            ok = True
            for p in stops:
                lat, lon = f.to_ll(*p)
                if not await self._steer(R, s, lat, lon, top, 60 + math.dist(here, p)):
                    ok = False
                    break
            if ok:
                while v.paused:
                    await asyncio.sleep(0.25)
                ok = await self.core.set_mode(s, LAND)
            if not ok:
                if not v.excluded and v.airborne and v.mode not in (LAND, RTL):
                    self.core.event("warn", "Did not land: it is hovering. Land it yourself", s)
                skipped.add(s)
                continue
            await self._until_landed(R, [s], 60 + top * 2.5)
            if not v.armed:
                v.task_state = "landed"
        if left := self._flying(R):
            raise Halt("could not land " + ", ".join(f"Drone {s}" for s in left))
