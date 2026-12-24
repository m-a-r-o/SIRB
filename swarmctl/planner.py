"""Area planning: splitting an area between drones, lawnmower lanes, routing
around no-fly zones, per-drone fences and a simple separation check.

Everything is computed in a local metric frame (see geo.LocalFrame). For lane
generation the frame is additionally rotated so that lanes run along +y; this
keeps the maths simple (lanes are vertical lines at fixed x).
"""
from __future__ import annotations

import heapq
import math
import uuid
from dataclasses import dataclass, field, asdict
from typing import Iterable

import numpy as np
from shapely import affinity
from shapely.geometry import LineString, MultiPolygon, Point, Polygon, box
from shapely.ops import split as shp_split, unary_union

from .geo import LocalFrame

# MAVLink command ids used in missions
NAV_WAYPOINT = 16
NAV_RTL = 20
NAV_LAND = 21
NAV_LOITER_TIME = 19
NAV_TAKEOFF = 22
DO_CHANGE_SPEED = 178
DO_SET_CAM_TRIGG_DIST = 206
FENCE_INCLUSION = 5001
FENCE_EXCLUSION = 5002

PLACES = (16, 17, 18, 19, 31, 82, 94)     # commands that fly to a position

FRAME_GLOBAL_REL = 3      # MAV_FRAME_GLOBAL_RELATIVE_ALT
FRAME_MISSION = 2         # MAV_FRAME_MISSION (for DO_ commands)


# --------------------------------------------------------------------------- #
# Mission items
# --------------------------------------------------------------------------- #
@dataclass
class MissionItem:
    command: int
    lat: float = 0.0
    lon: float = 0.0
    alt: float = 0.0
    p1: float = 0.0
    p2: float = 0.0
    p3: float = 0.0
    p4: float = 0.0
    frame: int = FRAME_GLOBAL_REL
    lane: int | None = None   # survey lane index, for progress tracking
    kind: str = ""            # human label: takeoff, transit, lane, land...
    raw: bool = False         # lat and lon hold plain numbers (x and y of a command without a position)

    def to_dict(self) -> dict:
        return asdict(self)


class items:
    """Helpers that mission plugins use to build missions."""

    @staticmethod
    def takeoff(alt: float) -> MissionItem:
        return MissionItem(NAV_TAKEOFF, alt=alt, kind="takeoff")

    @staticmethod
    def waypoint(ll: tuple[float, float], alt: float, lane: int | None = None,
                 kind: str = "waypoint", hold_s: float = 0.0) -> MissionItem:
        return MissionItem(NAV_WAYPOINT, ll[0], ll[1], alt, p1=hold_s, lane=lane, kind=kind)

    @staticmethod
    def speed(mps: float) -> MissionItem:
        return MissionItem(DO_CHANGE_SPEED, p1=1, p2=mps, p3=-1, frame=FRAME_MISSION, kind="speed")

    @staticmethod
    def camera_trigger(distance_m: float) -> MissionItem:
        return MissionItem(DO_SET_CAM_TRIGG_DIST, p1=distance_m, p3=1 if distance_m else 0,
                           frame=FRAME_MISSION, kind="camera")

    @staticmethod
    def land(ll: tuple[float, float]) -> MissionItem:
        return MissionItem(NAV_LAND, ll[0], ll[1], 0, kind="land")

    @staticmethod
    def rtl() -> MissionItem:
        return MissionItem(NAV_RTL, kind="rtl")


# --------------------------------------------------------------------------- #
# Geometry in the rotated frame
# --------------------------------------------------------------------------- #
def _polys(geom) -> list[Polygon]:
    if geom is None or geom.is_empty:
        return []
    if isinstance(geom, Polygon):
        return [geom]
    if isinstance(geom, MultiPolygon):
        return list(geom.geoms)
    if hasattr(geom, "geoms"):
        out = []
        for g in geom.geoms:
            out += _polys(g)
        return out
    return []


def auto_heading(poly_xy: Polygon) -> float:
    """Lane heading (deg from north) parallel to the polygon's longest edge."""
    coords = list(poly_xy.exterior.coords)
    best, hd = -1.0, 0.0
    for (x1, y1), (x2, y2) in zip(coords, coords[1:]):
        d = math.hypot(x2 - x1, y2 - y1)
        if d > best:
            best = d
            hd = math.degrees(math.atan2(x2 - x1, y2 - y1))
    return hd % 180.0


def split_strips(shape, weights: list[float]):
    """Cut `shape` (rotated frame) into len(weights) vertical strips whose areas
    are proportional to the weights. Returns (cells, cut_xs)."""
    minx, miny, maxx, maxy = shape.bounds
    total = shape.area
    wsum = sum(weights)
    cuts = [minx]
    acc = 0.0
    for w in weights[:-1]:
        acc += w / wsum
        target = total * acc
        lo, hi = cuts[-1], maxx
        for _ in range(60):
            mid = (lo + hi) / 2
            a = shape.intersection(box(minx - 1, miny - 1, mid, maxy + 1)).area
            if a < target:
                lo = mid
            else:
                hi = mid
        cuts.append((lo + hi) / 2)
    cuts.append(maxx)
    cells = [shape.intersection(box(cuts[i], miny - 1, cuts[i + 1], maxy + 1)) for i in range(len(weights))]
    return cells, cuts


class Router:
    """Shortest paths that avoid no-fly polygons (visibility graph)."""

    def __init__(self, obstacles: list[Polygon]):
        self.obstacles = obstacles
        self.inner = [o.buffer(-0.5) for o in obstacles]
        self.nodes: list[tuple[float, float]] = []
        for o in obstacles:
            self.nodes += list(o.exterior.coords)[:-1]

    def _clear(self, a, b) -> bool:
        if a == b:
            return True
        seg = LineString([a, b])
        return not any(i.intersects(seg) for i in self.inner if not i.is_empty)

    def route(self, a, b) -> list[tuple[float, float]]:
        """Return intermediate points (excluding a and b)."""
        if not self.obstacles or self._clear(a, b):
            return []
        pts = [a, b] + self.nodes
        dist = {0: 0.0}
        prev: dict[int, int] = {}
        pq = [(0.0, 0)]
        done = set()
        while pq:
            d, u = heapq.heappop(pq)
            if u in done:
                continue
            done.add(u)
            if u == 1:
                break
            for v in range(len(pts)):
                if v in done or not self._clear(pts[u], pts[v]):
                    continue
                nd = d + math.dist(pts[u], pts[v])
                if nd < dist.get(v, math.inf):
                    dist[v] = nd
                    prev[v] = u
                    heapq.heappush(pq, (nd, v))
        if 1 not in prev:
            return []  # no route found; caller's separation check will flag it
        path, n = [], prev[1]
        while n != 0:
            path.append(pts[n])
            n = prev[n]
        return path[::-1]


@dataclass
class Lane:
    index: int
    start: tuple[float, float]  # lat, lon
    end: tuple[float, float]


@dataclass
class DroneInfo:
    sysid: int
    home: tuple[float, float]           # lat, lon
    weight: float = 1.0                 # share of area in a split
    transit_alt: float = 0.0            # set by the planner
    profile: dict = field(default_factory=dict)


class PlanContext:
    """What a mission plugin gets to work with."""

    def __init__(self, frame: LocalFrame, heading: float, grid_x0: float, router: Router):
        self.frame = frame
        self.heading = heading
        self.grid_x0 = grid_x0
        self.router = router

    # rotated <-> lat/lon
    def _to_rot(self, ll):
        x, y = self.frame.to_xy(*ll)
        p = affinity.rotate(Point(x, y), self.heading, origin=(0, 0))
        return (p.x, p.y)

    def _from_rot(self, xy):
        p = affinity.rotate(Point(*xy), -self.heading, origin=(0, 0))
        return self.frame.to_ll(p.x, p.y)

    def lawnmower(self, cell_rot, spacing: float, start_near: tuple[float, float] | None = None) -> list[Lane]:
        """Boustrophedon lanes covering `cell_rot` (a rotated-frame geometry),
        on the layer-wide lane grid so neighbouring cells line up."""
        pieces = []
        for poly in _polys(cell_rot):
            cut = [poly]
            for hole in poly.interiors:
                hx0, _, hx1, _ = Polygon(hole).bounds
                for x in (hx0, hx1):
                    nxt = []
                    for p in cut:
                        ln = LineString([(x, p.bounds[1] - 1), (x, p.bounds[3] + 1)])
                        nxt += _polys(shp_split(p, ln)) if p.intersects(ln) else [p]
                    cut = nxt
            pieces += cut
        pieces = [p for p in pieces if p.area > 1.0]

        cur = self._to_rot(start_near) if start_near else None
        lanes_xy: list[tuple[tuple[float, float], tuple[float, float]]] = []
        remaining = pieces[:]
        while remaining:
            # build candidate lane sets for each piece, pick nearest start
            best = None
            for p in remaining:
                segs = self._piece_lanes(p, spacing)
                if not segs:
                    continue
                for flip_x in (False, True):
                    for up_first in (True, False):
                        order = segs[::-1] if flip_x else segs
                        seq = []
                        up = up_first
                        for (x, y0, y1) in order:
                            seq.append(((x, y0), (x, y1)) if up else ((x, y1), (x, y0)))
                            up = not up
                        d = math.dist(cur, seq[0][0]) if cur else 0.0
                        if best is None or d < best[0]:
                            best = (d, p, seq)
            if best is None:
                break
            _, p, seq = best
            remaining.remove(p)
            lanes_xy += seq
            cur = seq[-1][1]

        return [Lane(i, self._from_rot(a), self._from_rot(b)) for i, (a, b) in enumerate(lanes_xy)]

    def _piece_lanes(self, poly: Polygon, spacing: float):
        minx, miny, maxx, maxy = poly.bounds
        k0 = math.ceil((minx - self.grid_x0) / spacing - 0.5)
        xs = []
        k = k0
        while True:
            x = self.grid_x0 + (k + 0.5) * spacing
            if x >= maxx:
                break
            if x > minx:
                xs.append(x)
            k += 1
        if not xs:
            xs = [(minx + maxx) / 2]
        out = []
        for x in xs:
            inter = poly.intersection(LineString([(x, miny - 1), (x, maxy + 1)]))
            segs = [g for g in getattr(inter, "geoms", [inter]) if isinstance(g, LineString) and not g.is_empty]
            for g in sorted(segs, key=lambda s: s.bounds[1]):
                y0, y1 = g.bounds[1], g.bounds[3]
                if y1 - y0 > 0.5:
                    out.append((x, y0, y1))
        return out

    def route(self, a_ll, b_ll) -> list[tuple[float, float]]:
        """Lat/lon waypoints to fly between a and b without entering a no-fly zone."""
        a, b = self.frame.to_xy(*a_ll), self.frame.to_xy(*b_ll)
        return [self.frame.to_ll(*p) for p in self.router.route(a, b)]


# --------------------------------------------------------------------------- #
# Layers
# --------------------------------------------------------------------------- #
@dataclass
class Layer:
    id: str
    name: str
    kind: str                     # "split" | "individual"
    mission_type: str
    params: dict
    area: list[tuple[float, float]]
    nofly: list[list[tuple[float, float]]]
    drones: list[int]
    heading: float = 0.0
    cells: dict[int, list[list[tuple[float, float]]]] = field(default_factory=dict)
    missions: dict[int, list[MissionItem]] = field(default_factory=dict)
    fences: dict[int, dict] = field(default_factory=dict)
    stats: dict[int, dict] = field(default_factory=dict)
    warnings: list[str] = field(default_factory=list)
    visible: bool = True
    status: str = "saved"         # saved | uploaded | running | done
    launch: dict = field(default_factory=dict)   # take-off / landing options, see LAUNCH_DEFAULTS
    info: dict = field(default_factory=dict)     # numbers for the whole plan (photo spacing, batteries...)

    def to_dict(self) -> dict:
        return {
            "id": self.id, "name": self.name, "kind": self.kind, "mission_type": self.mission_type,
            "params": self.params, "area": self.area, "nofly": self.nofly, "drones": self.drones,
            "heading": self.heading, "visible": self.visible, "status": self.status, "launch": self.launch,
            "cells": {str(k): v for k, v in self.cells.items()},
            "missions": {str(k): [i.to_dict() for i in v] for k, v in self.missions.items()},
            "fences": {str(k): v for k, v in self.fences.items()},
            "stats": {str(k): v for k, v in self.stats.items()},
            "warnings": self.warnings, "info": self.info,
        }


def _rings_ll(geom, frame: LocalFrame, heading: float) -> list[list[tuple[float, float]]]:
    out = []
    for p in _polys(geom):
        p = affinity.rotate(p, -heading, origin=(0, 0))
        out.append([frame.to_ll(x, y) for x, y in p.exterior.coords])
    return out


def _fence_for(cell_xy, path_ll: list[tuple[float, float]], frame: LocalFrame,
               nofly_xy: list[Polygon], margin: float = 15.0) -> dict:
    """Inclusion polygon (cell + flight path corridor) plus exclusion polygons."""
    path_xy = [frame.to_xy(*p) for p in path_ll]
    corridor = LineString(path_xy).buffer(margin) if len(path_xy) >= 2 else Point(path_xy[0]).buffer(margin)
    region = unary_union([cell_xy.buffer(margin), corridor])
    region = max(_polys(region), key=lambda p: p.area)
    incl = Polygon(region.exterior)
    tol = 1.0
    while len(incl.exterior.coords) > 40:
        incl = incl.simplify(tol)
        tol *= 1.6
    return {
        "inclusion": [frame.to_ll(x, y) for x, y in list(incl.exterior.coords)[:-1]],
        "exclusions": [[frame.to_ll(x, y) for x, y in list(n.exterior.coords)[:-1]] for n in nofly_xy],
    }


def path_of(mission: list[MissionItem], home: tuple[float, float]) -> list[tuple[float, float, float]]:
    """3-D path (lat, lon, alt) the drone will fly, for drawing and checks."""
    pts = [(home[0], home[1], 0.0)]
    for it in mission:
        if it.command == NAV_TAKEOFF:
            pts.append((pts[-1][0], pts[-1][1], it.alt))
        elif it.command in PLACES:
            pts.append((*((it.lat, it.lon) if it.lat or it.lon else pts[-1][:2]), it.alt))
        elif it.command == NAV_LAND:
            lat, lon = (it.lat, it.lon) if it.lat or it.lon else pts[-1][:2]
            pts.append((lat, lon, pts[-1][2]))
            pts.append((lat, lon, 0.0))
        elif it.command == NAV_RTL and it.kind != "start_rtl":      # that one is only flown if the start never comes
            pts.append((home[0], home[1], pts[-1][2]))
            pts.append((home[0], home[1], 0.0))
    return pts


def landing_time(height: float) -> float:
    """Seconds from a height to the ground: ArduCopter slows down for the last 10 m."""
    return max(0.0, height - 10) / 1.5 + min(height, 10) / 0.5


LAUNCH_DEFAULTS = {
    "takeoff": "distance",   # gap: one drone every gap_s | waves: wave_size drones together, wave_gap_s apart
    "gap_s": 4.0,            # distance: each drone waits until the previous one is clear_m from its own launch spot
    "wave_size": 3,
    "wave_gap_s": 15.0,
    "clear_m": 15.0,
    "landing": "queue",      # finish: land when done | queue: one at a time, first come | battery: one at a time, lowest first
}
TAKEOFF_MODES = ("gap", "waves", "distance")
LANDING_MODES = ("finish", "queue", "battery")


def launch_options(raw: dict | None) -> dict:
    """Validated take-off and landing options."""
    o = dict(LAUNCH_DEFAULTS)
    for k, v in (raw or {}).items():
        if k in o and v not in (None, ""):
            o[k] = type(LAUNCH_DEFAULTS[k])(v)
    if o["takeoff"] not in TAKEOFF_MODES:
        raise ValueError(f"Unknown take-off order {o['takeoff']}")
    if o["landing"] not in LANDING_MODES:
        raise ValueError(f"Unknown landing order {o['landing']}")
    if not 1 <= o["gap_s"] <= 120:
        raise ValueError("Take-off gap must be 1–120 s")
    if not 1 <= o["wave_size"] <= 100:
        raise ValueError("Wave size must be 1–100 drones")
    if not 5 <= o["wave_gap_s"] <= 600:
        raise ValueError("Time between waves must be 5–600 s")
    if not 5 <= o["clear_m"] <= 200:
        raise ValueError("Clear distance must be 5–200 m")
    return o


def launch_offsets(order: list[int], launch: dict, speed: float, transit_alts: dict[int, float]) -> dict[int, float]:
    """Estimated take-off time of each drone after Launch, for the separation check.
    (For 'distance' it is an estimate: climb to transit altitude, then fly clear_m.)"""
    o, t, out = launch, 0.0, {}
    for k, s in enumerate(order):
        if o["takeoff"] == "waves":
            out[s] = (k // o["wave_size"]) * o["wave_gap_s"]
        elif o["takeoff"] == "distance":
            out[s] = t
            t += transit_alts.get(s, 50.0) / 2.5 + o["clear_m"] / max(speed, 1.0) + 2.0
        else:
            out[s] = k * o["gap_s"]
    return out


def add_land_holds(layer: "Layer", hold_s: float) -> None:
    """Queued landing: before each LAND, hover at the previous waypoint's height above the landing
    spot for up to hold_s. The ground station releases one drone at a time by setting its current
    mission item to the LAND; if the link is lost the hold simply times out and the drone lands."""
    for s, items in layer.missions.items():
        out = []
        for it in items:
            if it.command == NAV_LAND:
                prev = next((p for p in reversed(out) if p.command == NAV_WAYPOINT), None)
                alt = prev.alt if prev else 20.0
                out.append(MissionItem(NAV_LOITER_TIME, it.lat, it.lon, alt, p1=round(hold_s), kind="land_hold"))
            out.append(it)
        layer.missions[s] = out


def prepare_geometry(area, nofly, params: dict, nofly_margin: float = 8.0) -> dict:
    """Local frame, usable area (no-fly zones cut out with a margin), lane heading and the
    planning context. Shared by full planning and the aircraft-free survey grid preview."""
    if len(area) < 3:
        raise ValueError("Area needs at least 3 points")
    frame = LocalFrame(*area[0])
    area_xy = Polygon([frame.to_xy(*p) for p in area]).buffer(0)
    if area_xy.is_empty or area_xy.area < 1.0:
        raise ValueError("The area has no size: check its corners")
    nofly_raw = [Polygon([frame.to_xy(*p) for p in nf]).buffer(0) for nf in nofly if len(nf) >= 3]
    nofly_xy = [n.buffer(nofly_margin) for n in nofly_raw]   # planning keeps this margin from the zone
    usable = area_xy.difference(unary_union(nofly_xy)) if nofly_xy else area_xy
    if usable.is_empty:
        raise ValueError("No usable area left after removing no-fly zones")
    heading = params.get("heading")
    heading = float(heading) % 180.0 if heading not in (None, "") else auto_heading(area_xy)
    usable_r = affinity.rotate(usable, heading, origin=(0, 0))
    router = Router(nofly_xy)
    ctx = PlanContext(frame, heading, usable_r.bounds[0], router)
    return {"frame": frame, "nofly_raw": nofly_raw, "heading": heading, "usable_r": usable_r, "ctx": ctx,
            "area_m2": area_xy.area, "usable_m2": usable.area}


def survey_grid(area, nofly, spacing: float, heading=None) -> dict:
    """The survey lanes over the whole area, before any drone is assigned (read-only preview)."""
    if not spacing or spacing < 1:
        raise ValueError("Lane spacing must be at least 1 m")
    g = prepare_geometry(area, nofly, {"heading": heading})
    lanes = g["ctx"].lawnmower(g["usable_r"], spacing)
    if len(lanes) > 5000:
        raise ValueError("That is more than 5000 lanes: increase the lane spacing")
    return {"heading": round(g["heading"], 1), "auto_heading": heading in (None, ""),
            "lanes": [[list(l.start), list(l.end)] for l in lanes], "count": len(lanes),
            "area_m2": round(g["area_m2"]), "usable_m2": round(g["usable_m2"])}


def plan_layer(*, kind: str, mission, params: dict, area: list[tuple[float, float]],
               nofly: list[list[tuple[float, float]]], drones: list[DroneInfo],
               name: str = "", nofly_margin: float = 8.0) -> Layer:
    """Plan one layer. `mission` is a MissionType instance (plugin)."""
    if len(area) < 3:
        raise ValueError("Area needs at least 3 points")
    if not drones:
        raise ValueError("Pick at least one drone")
    if kind == "individual" and len(drones) != 1:
        raise ValueError("An individual plan is for exactly one drone")

    g = prepare_geometry(area, nofly, params, nofly_margin)
    frame, nofly_raw, heading, usable_r, ctx = g["frame"], g["nofly_raw"], g["heading"], g["usable_r"], g["ctx"]

    # order drones by where they launch, across the sweep, so transit paths don't cross
    def home_rx(d: DroneInfo):
        return ctx._to_rot(d.home)[0]
    ordered = sorted(drones, key=home_rx)
    cells, _ = split_strips(usable_r, [max(d.weight, 0.05) for d in ordered])

    layer = Layer(id=uuid.uuid4().hex[:8], name=name or ("Area split" if kind == "split" else f"Drone {drones[0].sysid}"),
                  kind=kind, mission_type=mission.name, params=params, area=area, nofly=nofly,
                  drones=[d.sysid for d in ordered], heading=heading)

    for d, cell_r in zip(ordered, cells):
        if cell_r.is_empty:
            layer.warnings.append(f"Drone {d.sysid} got an empty cell")
            continue
        mission_items = list(mission.plan(cell_r, d, ctx))
        layer.missions[d.sysid] = mission_items
        layer.cells[d.sysid] = _rings_ll(cell_r, frame, heading)
        path = path_of(mission_items, d.home)
        cell_xy = affinity.rotate(cell_r, -heading, origin=(0, 0))
        layer.fences[d.sysid] = _fence_for(cell_xy, [p[:2] for p in path], frame, nofly_raw)
        layer.stats[d.sysid] = mission_stats(mission_items, path, params)
    return layer


def mission_stats(mission: list[MissionItem], path, params: dict) -> dict:
    speed = float(params.get("speed", 8) or 8)
    length = 0.0
    f = LocalFrame(path[0][0], path[0][1])
    for a, b in zip(path, path[1:]):
        ax, ay = f.to_xy(a[0], a[1])
        bx, by = f.to_xy(b[0], b[1])
        length += math.hypot(bx - ax, by - ay)
    vert = sum(abs(b[2] - a[2]) for a, b in zip(path, path[1:]))
    lanes = len({i.lane for i in mission if i.lane is not None})
    turns = sum(1 for i in mission if i.command == NAV_WAYPOINT)
    t = length / speed + vert / 2.0 + turns * 2.0
    return {"lanes": lanes, "length_m": round(length), "est_time_s": round(t)}


# --------------------------------------------------------------------------- #
# Separation check
# --------------------------------------------------------------------------- #
def _sample(path, frame: LocalFrame, speed: float, climb: float, t0: float, dt: float, T: int):
    out = np.full((T, 3), np.nan)
    xyz = [(*frame.to_xy(p[0], p[1]), p[2]) for p in path]
    t = t0
    segs = []
    for a, b in zip(xyz, xyz[1:]):
        h = math.hypot(b[0] - a[0], b[1] - a[1])
        v = abs(b[2] - a[2])
        dur = max(h / speed, v / climb, 1e-3)
        segs.append((t, dur, a, b))
        t += dur
    for (ts, dur, a, b) in segs:
        i0, i1 = int(math.ceil(ts / dt)), int(math.floor((ts + dur) / dt))
        for i in range(max(i0, 0), min(i1, T - 1) + 1):
            f = (i * dt - ts) / dur
            out[i] = [a[k] + (b[k] - a[k]) * f for k in range(3)]
    return out, t


def separation_check(paths: dict[int, list[tuple[float, float, float]]], *, speed: float = 8.0,
                     starts: dict[int, float] | None = None, stagger_s: float = 4.0,
                     min_h: float = 10.0, min_v: float = 4.0, dt: float = 0.5,
                     landing_queued: bool = False, together: Iterable[set] = ()) -> list[str]:
    """Fly every path at nominal speed, each starting at its launch time (`starts`, seconds after
    Launch; default stagger_s apart in id order), and report any pair that comes closer than min_h
    horizontally while within min_v vertically. 0.5 s steps: two drones closing at 10 m/s move
    5 m between samples, well inside the 10 m limit, so a crossing cannot slip between steps.
    Drones in the same `together` set fly in formation: they are close on purpose."""
    if len(paths) < 2:
        return []
    first = next(iter(paths.values()))[0]
    frame = LocalFrame(first[0], first[1])
    if landing_queued:
        # queued landing: one drone descends at a time while the others hold at their own transit
        # height above their own spot, so the final descents are not flown at the same time
        paths = {s: (p[:-1] if len(p) > 2 and p[-1][2] == 0.0 else p) for s, p in paths.items()}
    ids = sorted(paths)
    t0 = {sid: (starts or {}).get(sid, k * stagger_s) for k, sid in enumerate(ids)}
    T = 1
    for sid in ids:
        _, end = _sample(paths[sid], frame, speed, 2.5, t0[sid], dt, 1)
        T = max(T, int(end / dt) + 2)
    T = min(T, 40000)
    arr = np.stack([_sample(paths[sid], frame, speed, 2.5, t0[sid], dt, T)[0] for sid in ids])
    airborne = arr[:, :, 2] > 2.0
    warnings = []
    for i in range(len(ids)):
        for j in range(i + 1, len(ids)):
            if any(ids[i] in t and ids[j] in t for t in together):
                continue
            both = airborne[i] & airborne[j]
            if not both.any():
                continue
            dh = np.hypot(arr[i, :, 0] - arr[j, :, 0], arr[i, :, 1] - arr[j, :, 1])
            dv = np.abs(arr[i, :, 2] - arr[j, :, 2])
            bad = both & (dh < min_h) & (dv < min_v)
            if bad.any():
                t = int(np.argmax(bad)) * dt
                warnings.append(f"Drones {ids[i]} and {ids[j]} come within {min_h:.0f} m about {t:.0f} s after launch")
    return warnings


def assign_transit_alts(drones: Iterable[DroneInfo], base: float, step: float) -> None:
    for k, d in enumerate(sorted(drones, key=lambda d: d.sysid)):
        d.transit_alt = base + k * step
