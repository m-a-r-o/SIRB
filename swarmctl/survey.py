"""Photo surveys: where the lines go, where each photo is taken, and the missions that fly them.

Works in metres in a frame turned so the survey lines run along +y (as planner.py does).

Three rules make sure nothing is left out:
  * the outer lines are never more than half a line spacing from the edge of the area;
  * drones are divided between lines, never through one;
  * photo positions on a line are fixed first, and the line is made to start and end on one, so
    neighbouring drones' photos carry on at the same spacing across the join.
"""
from __future__ import annotations

import math
import uuid
from dataclasses import dataclass

from shapely import affinity
from shapely.geometry import LineString, Polygon, box
from shapely.ops import unary_union

from . import camera as cam_
from . import commands as cmds
from . import planner as P
from . import timing
from .geo import LocalFrame

TAIL = 0.3              # flown past the last photo, in photo spacings: ArduPilot's photos come slightly late
CLIMB_MPS, ACCEL = 2.5, 2.5
DEFAULT_BATTERY_MIN = 20.0
USABLE_BATTERY = 0.8    # plan to land with a fifth left
MAX_ITEMS = 700         # what a common flight controller stores
START_HOLD_S = 900      # how long a drone of a timed cross grid waits for the others before it goes home
WHEN = ("start", "line_start", "line_end", "end")


@dataclass
class Seg:
    """One piece of a survey line. y0..y1 are the first and last photo; lo..hi may be flown."""
    line: int
    x: float
    y0: float
    y1: float
    lo: float
    hi: float


def line_positions(lo: float, hi: float, spacing: float) -> list[float]:
    """Lines `spacing` apart, centred, so the outer ones are at most half a spacing from each edge."""
    n = max(1, math.ceil((hi - lo) / spacing - 1e-6))
    first = lo + ((hi - lo) - (n - 1) * spacing) / 2
    return [first + i * spacing for i in range(n)]


def _merge(spans):
    out = []
    for a, b in sorted(spans):
        if out and a <= out[-1][1] + 0.5:
            out[-1][1] = max(out[-1][1], b)
        else:
            out.append([a, b])
    return out


def _subtract(span, holes):
    parts = [list(span)]
    for h0, h1 in holes:
        nxt = []
        for a, b in parts:
            if h1 <= a or h0 >= b:
                nxt.append([a, b])
                continue
            if h0 > a:
                nxt.append([a, h0])
            if h1 < b:
                nxt.append([h1, b])
        parts = nxt
    return parts


def _crossings(poly, x: float) -> list[tuple[float, float]]:
    b = poly.bounds
    inter = poly.intersection(LineString([(x, b[1] - 1), (x, b[3] + 1)]))
    return [(g.bounds[1], g.bounds[3]) for g in getattr(inter, "geoms", [inter])
            if isinstance(g, LineString) and not g.is_empty]


def survey_lines(area_r, nofly_r: list, spacing: float, photo_step: float | None) -> list[Seg]:
    """Every line over the whole area. A line covers all of the area within half a spacing of it, so
    slanted edges are photographed to the end, and it breaks at no-fly zones."""
    x0, _, x1, _ = area_r.bounds
    out = []
    for i, x in enumerate(line_positions(x0, x1, spacing)):
        strip = area_r.intersection(box(x - spacing / 2, area_r.bounds[1] - 1, x + spacing / 2, area_r.bounds[3] + 1))
        holes = [s for z in nofly_r for s in _crossings(z, x)]
        for span in _merge([(p.bounds[1], p.bounds[3]) for p in P._polys(strip) if p.area > 0.01]):
            for a, b in _subtract(span, holes):
                if b - a < 1.0:
                    continue
                # how far the line may stretch before it meets a no-fly zone
                lo = max([h1 for _, h1 in holes if h1 <= a + 1e-6], default=-math.inf)
                hi = min([h0 for h0, _ in holes if h0 >= b - 1e-6], default=math.inf)
                if photo_step:
                    n = max(1, math.ceil((b - a) / photo_step - 1e-6))
                    grow = (n * photo_step - (b - a)) / 2
                    y0, y1 = a - grow, b + grow
                    if y0 < lo:
                        y0, y1 = lo, lo + n * photo_step
                    if y1 > hi:
                        y0, y1 = hi - n * photo_step, hi
                    while y0 < lo - 1e-6 and n > 1:          # boxed in on both sides: fit what goes
                        n -= 1
                        y0 = hi - n * photo_step
                    if y0 < lo - 1e-6:
                        y0, y1 = a, b
                else:
                    y0, y1 = a, b
                out.append(Seg(i, x, y0, y1, lo, hi))
    return out


def _pieces(segs: list[Seg]) -> list[list[Seg]]:
    """Group lines that can be swept side by side, one after another. A new group starts where a line
    splits round a hole or a notch, or joins again."""
    by_line: dict[int, list[Seg]] = {}
    for s in segs:
        by_line.setdefault(s.line, []).append(s)
    touch = lambda a, b: min(a.y1, b.y1) - max(a.y0, b.y0) > 0
    out, open_ = [], {}
    for i in sorted(by_line):
        nxt = {}
        for s in by_line[i]:
            before = [t for t in by_line.get(i - 1, []) if touch(s, t)]
            piece = None
            if len(before) == 1 and sum(touch(before[0], t) for t in by_line[i]) == 1:
                piece = open_.get(id(before[0]))
            if piece is None:
                piece = []
                out.append(piece)
            piece.append(s)
            nxt[id(s)] = piece
        open_ = nxt
    return out


def fly_order(segs: list[Seg], start: tuple[float, float]) -> list[tuple[Seg, bool]]:
    """Back and forth over each group, nearest group first. Returns (line, flown upwards?)."""
    left, cur, out = _pieces(segs), start, []
    while left:
        best = None
        for piece in left:
            for order in (piece, piece[::-1]):
                for up in (True, False):
                    s = order[0]
                    d = math.dist(cur, (s.x, s.y0 if up else s.y1))
                    if best is None or d < best[0] - 1e-6:
                        best = (d, piece, order, up)
        _, piece, order, up = best
        left.remove(piece)
        for k, s in enumerate(order):
            out.append((s, up ^ bool(k % 2)))
        last, last_up = out[-1]
        cur = (last.x, last.y1 if last_up else last.y0)
    return out


def share_lines(area_r, xs: list[float], weights: list[float]) -> list[float]:
    """Where to divide the area between drones: by area, moved to halfway between two lines, with at
    least one line each. Returns len(weights)+1 positions."""
    if len(xs) < len(weights):
        raise ValueError(f"Only {len(xs)} survey line{'s' if len(xs) != 1 else ''} for {len(weights)} drones. "
                         "Use fewer drones, turn the grid, or bring the lines closer")
    _, cuts = P.split_strips(area_r, weights)
    n, k, ends = len(xs), len(weights), [cuts[0]]
    used = 0
    for i, c in enumerate(cuts[1:-1], 1):
        used = min(max(sum(x < c for x in xs), used + 1), n - (k - i))
        ends.append((xs[used - 1] + xs[used]) / 2)
    return ends + [cuts[-1]]


def clip_to_cell(seg: Seg, y0: float, y1: float, step: float | None, first: bool, last: bool) -> Seg | None:
    """The part of a crossing line that belongs to one drone: whole photos only, so the next drone's
    photos carry on one spacing later. The outer drones keep what reaches past the area."""
    lo, hi = (-math.inf if first else y0), (math.inf if last else y1)
    if not step:
        a, b = max(seg.y0, lo), min(seg.y1, hi)
        return Seg(seg.line, seg.x, a, b, seg.lo, seg.hi) if b - a > 1 else None
    n = round((seg.y1 - seg.y0) / step)
    if abs(seg.y0 + n * step - seg.y1) > 1e-3:          # a line boxed in by no-fly zones: not on whole steps
        n = math.floor((seg.y1 - seg.y0) / step)
    ks = [k for k in range(n + 1) if lo - 1e-9 <= seg.y0 + k * step < hi - 1e-9]
    if not ks:
        return None
    return Seg(seg.line, seg.x, seg.y0 + ks[0] * step, seg.y0 + ks[-1] * step, seg.lo, seg.hi)


# --------------------------------------------------------------------------- missions
def leg_time(d: float, v: float) -> float:
    """Seconds to fly d metres from stop to stop at up to v m/s."""
    return d / v + v / ACCEL if d >= v * v / ACCEL else 2 * math.sqrt(max(d, 0) / ACCEL)


def flight_time(path, speed: float, waits: float = 0.0) -> tuple[float, float]:
    """(seconds, metres over the ground) along a lat, lon, height path."""
    f = LocalFrame(path[0][0], path[0][1])
    t, length = waits, 0.0
    for a, b in zip(path, path[1:]):
        d = math.dist(f.to_xy(a[0], a[1]), f.to_xy(b[0], b[1]))
        v = abs(b[2] - a[2])
        # landing is slow near the ground: about 0.5 m/s for the last 10 m
        vert = v / CLIMB_MPS if b[2] > a[2] else (max(0, v - 10) / 1.5 + min(v, 10) / 0.5 if b[2] == 0 else v / 1.5)
        t += max(leg_time(d, speed) if d > 0.1 else 0, vert)
        length += d
    return t, length


def batteries(seconds: float, profile: dict, battery_min: float) -> int:
    per = float(profile.get("endurance_min") or battery_min) * 60 * USABLE_BATTERY
    return max(1, math.ceil(seconds / per))


def command_item(raw: dict) -> P.MissionItem:
    """One command from the page as a checked mission item."""
    cid = int(raw.get("command") or 0)
    frame = int(raw["frame"]) if raw.get("frame") not in (None, "") else (3 if cmds.located(cid) else 2)
    v = {k: float(raw.get(k) or 0) for k in cmds.FIELDS}
    if why := cmds.check(cid, frame, v):
        raise ValueError(why[0])
    it = P.MissionItem(cid, v["x"], v["y"], v["z"], v["p1"], v["p2"], v["p3"], v["p4"], frame=frame, kind="command")
    it.raw = not cmds.located(cid) and (frame == 2 or cid in cmds.CATALOGUE)   # x and y are plain numbers
    return it


def plan_photo_layer(*, mission, kind: str, area, nofly, drones: list[P.DroneInfo], name: str = "",
                     nofly_margin: float = 8.0) -> P.Layer:
    """Plan a divided grid, a cross grid (the same area again at right angles) or one drone's own grid."""
    v = mission.values()
    if kind == "individual" and len(drones) != 1:
        raise ValueError("An individual plan is for exactly one drone")
    g = survey_geometry(area, nofly, v, nofly_margin)
    frame, heading, step, n = g["frame"], g["heading"], g["step"], g["numbers"]
    ctx, area_r = g["ctx"], g["area_r"]
    ordered = sorted(drones, key=lambda d: ctx._to_rot(d.home)[0])
    xs = sorted({s.x for s in g["segs"]})

    commands = list(v.get("commands") or [])
    for c in commands:
        if c.get("when") not in WHEN:
            raise ValueError("Choose when each command runs")
        cid = int(c.get("command") or 0)
        if cid in (P.NAV_TAKEOFF, P.NAV_LAND, P.NAV_RTL) and not (cid != P.NAV_TAKEOFF and c["when"] == "end"):
            raise ValueError(f"{cmds.label(cid)} can't go inside a survey: SIRB adds take-off and landing itself")
    at = lambda when: [c for c in commands if c["when"] == when]

    L = P.Layer(id=uuid.uuid4().hex[:8], name=name or (mission.title(kind, drones)), kind=kind,
                mission_type=mission.name, params=v, area=area, nofly=nofly, drones=[d.sysid for d in ordered],
                heading=heading)
    speed = v["speed"]
    together, why_not = None, ""
    if g["cross"] and len(ordered) > 1 and v.get("passes") == "together":
        together, why_not = plan_together(g, ordered, v, step, commands)
    if together:
        ends = together["ends"]
    else:
        ends = share_lines(area_r, xs, [max(d.weight, 0.05) for d in ordered])
    total_photos, planned = 0, []
    miny, maxy = area_r.bounds[1] - 1, area_r.bounds[3] + 1
    for k, d in enumerate(ordered):
        u = together["cell_of"][d.sysid] if together else k
        first, last = u == 0, u == len(ends) - 2
        x0, x1 = ends[u], ends[u + 1]
        mine = [s for s in g["segs"] if (first or s.x > x0) and (last or s.x <= x1)]
        cell = area_r.difference(unary_union(g["nofly_r"])).intersection(box(x0, miny, x1, maxy)) \
            if g["nofly_r"] else area_r.intersection(box(x0, miny, x1, maxy))
        timed = together["drones"][d.sysid] if together else None
        if timed:
            lines = timed["lines"]
        else:                                # 1st pass, then the crossing pass from wherever the first one ends
            lines = _fly(g, mine, ctx._to_rot(d.home), step, 0)
            if g["cross"]:
                c2 = g["cross"]["ctx"]
                lines += _fly(g["cross"], _crossing(g, x0, x1, step, first, last), c2._to_rot(lines[-1][1] if lines else d.home), step, 1)
        items, photos = _build(lines, d, ctx, v, step, n, at, timed and timed["speeds"])
        L.missions[d.sysid] = items
        L.cells[d.sysid] = P._rings_ll(cell, frame, heading)
        path = P.path_of(items, d.home)
        cell_xy = affinity.rotate(cell, -heading, origin=(0, 0))
        L.fences[d.sysid] = P._fence_for(cell_xy, [p[:2] for p in path], frame, g["nofly_raw"])
        waits = sum(i.p1 for i in items if i.command == 93 and i.p1 > 0)
        secs, metres = flight_time(path, speed, waits)
        if timed:
            secs = timed["before"] + timed["flight"] + P.landing_time(d.transit_alt or v["altitude"])
        nb = batteries(secs, d.profile, v["battery_min"])
        L.stats[d.sysid] = {"lanes": len(lines), "length_m": round(metres), "est_time_s": round(secs),
                            "photos": photos, "batteries": nb}
        planned.append((d, nb))
        total_photos += photos
        if len(items) > MAX_ITEMS:
            L.warnings.append(f"Drone {d.sysid} gets {len(items)} mission items. Many flight controllers hold about "
                              f"{MAX_ITEMS + 20}: use more drones or a smaller area")
    L.info = {**{k: (round(x, 3) if isinstance(x, float) else x) for k, x in n.items()},
              "photos": total_photos, "batteries": sum(b for _, b in planned), "area_m2": round(g["area_m2"]),
              "usable_m2": round(g["usable_m2"]), "passes": 2 if g["cross"] else 1, "photo_step": step}
    L.warnings += grid_warnings(v, n, [d.sysid for d, b in planned if b > 1])
    if together:
        L.info["timing"] = together["info"]
        if together["info"]["gap_m"] < timing.gaps(speed)[-1] - 0.5:
            L.warnings.append(f"The crossings are timed only {together['info']['gap_m']:.0f} m apart")
    elif why_not:
        L.warnings.append(f"The two directions are not flown together: {why_not}. Each drone flies both")
    return L


def _crossing(g, x0, x1, step, first, last) -> list[Seg]:
    """The crossing lines inside one strip: turned 90 degrees more, the strip x0..x1 lies along them."""
    parts = (clip_to_cell(s, x0, x1, step, first, last) for s in g["cross"]["segs"])
    return [p for p in parts if p]


def _fly(grid, segs, start, step, which: int) -> list[tuple]:
    """Lines in flying order from `start` (in that grid's turned frame), as (start, end, length, photos, pass)."""
    return [_ends(s, up, step, grid["ctx"]._from_rot) + (which,) for s, up in fly_order(segs, start)]


def plan_together(g, ordered, v, step, commands) -> tuple[dict | None, str]:
    """Cross grid with the two directions flown at the same time. Drones work in pairs, each pair in its own
    strip: one flies the lines, the other the crossing lines, timed so they pass every crossing apart. With an
    odd number the last drone flies both directions of a smaller strip.
    Returns (plan, "") or (None, why it can't be done)."""
    for c in commands:
        cid = int(c.get("command") or 0)
        if cid == 178:
            return None, "a speed command would upset the timing"
        if cid == 177 or (cmds.is_nav(cid) and cid != 93):
            return None, f"{cmds.label(cid)} would upset the timing"
        if cid == 93 and not float(c.get("p1") or 0) > 0:
            return None, "a wait until a time of day would upset the timing"
    waits = {w: sum(float(c.get("p1") or 0) for c in commands if c["when"] == w and int(c["command"]) == 93) for w in WHEN}
    ctx, frame, alt, speed = g["ctx"], g["frame"], v["altitude"], v["speed"]
    units = [ordered[i:i + 2] for i in range(0, len(ordered), 2)]
    xs = sorted({s.x for s in g["segs"]})
    ends = share_lines(g["area_r"], xs, [sum(max(d.weight, 0.05) for d in u) for u in units])
    xy = lambda p, z: (*frame.to_xy(*p), z)
    choices, kept, cell_of = {}, {}, {}
    for k, unit in enumerate(units):
        first, last = k == 0, k == len(units) - 1
        mine = [s for s in g["segs"] if (first or s.x > ends[k]) and (last or s.x <= ends[k + 1])]
        across = _crossing(g, ends[k], ends[k + 1], step, first, last)
        for j, d in enumerate(unit):
            jobs = [(g, mine, 0), (g["cross"], across, 1)]
            jobs = jobs if len(unit) == 1 else [jobs[j]]
            cell_of[d.sysid] = k
            choices[d.sysid], kept[d.sysid] = [], []
            transit = d.transit_alt or alt
            grid, segs, _ = jobs[0]
            if not segs:
                return None, "the area is too small to share"
            box_x, box_y = [s.x for s in segs], [y for s in segs for y in (s.y0, s.y1)]
            for corner in ((x, y) for x in (min(box_x), max(box_x)) for y in (min(box_y), max(box_y))):
                lines = _fly(grid, segs, corner, step, jobs[0][2])
                for grid2, segs2, which in jobs[1:]:
                    lines += _fly(grid2, segs2, grid2["ctx"]._to_rot(lines[-1][1]), step, which)
                if any(lines == other for other in kept[d.sysid]):
                    continue
                blocks, prev = [], None
                for i, (a, b, *_) in enumerate(lines):
                    turn = [("to", xy(p, alt)) for p in ctx.route(prev, a)] if prev else []
                    blocks.append(turn + [("to", xy(a, alt)), ("wait", waits["line_start"] + (waits["start"] if i == 0 else 0)),
                                          ("to", xy(b, alt)), ("wait", waits["line_end"])])
                    prev = b
                blocks.append([("wait", waits["end"]), ("to", xy(prev, transit))]
                              + [("to", xy(p, transit)) for p in [*ctx.route(prev, d.home), d.home]])
                blocks = [[m for m in bl if m[1]] for bl in blocks]
                there = [d.home, *ctx.route(d.home, lines[0][0]), lines[0][0]]
                lead_in = sum(leg_time(math.dist(frame.to_xy(*p), frame.to_xy(*q)), speed) for p, q in zip(there, there[1:]))
                choices[d.sysid].append(timing.Choice(xy(lines[0][0], transit), blocks, lead_in))
                kept[d.sysid].append(lines)
    got = timing.plan(choices, speed)
    if got is None:
        return None, "no timing keeps the drones apart in this area"
    timed, _ = got
    # they climb out one after another, then wait for each other above their first lines
    order = [d.sysid for d in ordered]
    alts = {d.sysid: d.transit_alt or alt for d in ordered}
    off = P.launch_offsets(order, P.launch_options(None), speed, alts)
    ready = {s: off[s] + alts[s] / CLIMB_MPS + choices[s][timed[s].choice].lead_in for s in order}
    start = max(ready.values())
    near, pair, _ = timing.closest({s: t.track for s, t in timed.items()})
    return {"ends": ends, "cell_of": cell_of,
            "drones": {s: {"lines": kept[s][t.choice], "speeds": t.speeds, "flight": t.track.duration,
                           "before": start - off[s] + t.offset} for s, t in timed.items()},
            "info": {"gap_m": round(min(near, 999.0), 1), "offsets": {str(s): round(t.offset, 1) for s, t in timed.items()},
                     "duration_s": round(max(t.offset + t.track.duration for t in timed.values()))}}, ""


def _ends(s: Seg, up: bool, step, ll):
    """(first photo, end of the line, photo length, photos) for a line flown up or down."""
    span = s.y1 - s.y0
    if step:
        tail = TAIL * step
        end = min(s.y1 + tail, s.hi) if up else max(s.y0 - tail, s.lo)
        n = math.floor(span / step + 1e-6) + 1
    else:
        end, n = (s.y1 if up else s.y0), 0
    a = (s.x, s.y0 if up else s.y1)
    return ll(a), ll((s.x, end)), span, n


def _build(lines, d: P.DroneInfo, ctx, v, step, n, at, speeds=None) -> tuple[list[P.MissionItem], int]:
    """The mission for these lines. `speeds` (timed flights only) gives one for each line and one for the way
    home; the drone then waits above its first line until SIRB starts everybody together (see crossgrid.py)."""
    mi = P.items
    alt, transit = v["altitude"], d.transit_alt or v["altitude"]
    out = [mi.takeoff(transit), mi.speed(v["speed"])]
    first_of: dict[int, int] = {}            # line number (1..) -> index in out of its first item
    jumps = []

    def add(cs):
        for c in cs:
            it = command_item(c)
            if it.command == 177:
                jumps.append((it, int(it.p1)))
            out.append(it)
    if not lines:
        return out, 0
    for p in ctx.route(d.home, lines[0][0]):
        out.append(mi.waypoint(p, transit, kind="transit"))
    out.append(mi.waypoint(lines[0][0], transit, kind="transit"))
    if v["gimbal"] is not None:
        out.append(P.MissionItem(1000, p1=v["gimbal"], frame=P.FRAME_MISSION, kind="gimbal"))
    photos, prev = 0, None
    now = v["speed"]
    if speeds:
        if speeds[0] != now:
            out.append(mi.speed(speeds[0]))
            now = speeds[0]
        # never started: it flies home by itself. The start skips over that item
        out.append(P.MissionItem(P.NAV_LOITER_TIME, *lines[0][0], transit, p1=START_HOLD_S, kind="start_hold"))
        out.append(P.MissionItem(P.NAV_RTL, kind="start_rtl"))
    for i, (a, b, _, count, _p) in enumerate(lines):
        if speeds and speeds[i] != now:
            out.append(mi.speed(speeds[i]))
            now = speeds[i]
        if prev is not None:
            for p in ctx.route(prev, a):
                out.append(mi.waypoint(p, alt, kind="connector"))
        first_of[i + 1] = len(out)
        out.append(mi.waypoint(a, alt, lane=i, kind="lane"))
        if i == 0:
            add(at("start"))
        add(at("line_start"))
        if v["trigger"] == "distance":
            out.append(mi.camera_trigger(step))
        elif v["trigger"] == "time":
            out.append(P.MissionItem(2000, p2=round(step / now, 3), frame=P.FRAME_MISSION, kind="camera"))
        out.append(mi.waypoint(b, alt, lane=i, kind="lane"))
        if v["trigger"] == "distance":
            out.append(mi.camera_trigger(0))
        elif v["trigger"] == "time":
            out.append(P.MissionItem(2001, frame=P.FRAME_MISSION, kind="camera"))
        add(at("line_end"))
        photos += count
        prev = b
    add(at("end"))
    for it, line in jumps:
        if line not in first_of:
            raise ValueError(f"Repeat from a point: drone {d.sysid} has no line {line}")
        it.p1 = first_of[line] + 1           # mission item numbers start at 1 (0 is home)
    if out[-1].command in (P.NAV_RTL, P.NAV_LAND):
        return out, photos                   # the last command already ends the flight
    if speeds and speeds[-1] != now:
        out.append(mi.speed(speeds[-1]))
    out.append(mi.waypoint(prev, transit, kind="transit"))
    for p in ctx.route(prev, d.home):
        out.append(mi.waypoint(p, transit, kind="transit"))
    out.append(mi.waypoint(d.home, transit, kind="transit"))
    out.append(mi.land(d.home))
    return out, photos


def survey_geometry(area, nofly, v: dict, nofly_margin: float = 8.0) -> dict:
    """Lines and photo spacing over the whole area for one set of options, before drones are chosen."""
    if len(area) < 3:
        raise ValueError("Area needs at least 3 points")
    cam = cam_.Camera.from_dict(v.get("camera"))
    n = cam_.numbers(cam, v["altitude"], v["front_overlap"], v["side_overlap"], v["speed"], v.get("line_spacing"))
    spacing = n["line_spacing_m"]
    if spacing < 1:
        raise ValueError(f"The lines would be only {spacing:.2f} m apart. Fly higher or lower the side overlap")
    step = n["photo_spacing_m"] if v["trigger"] != "off" else None
    if step is not None and step < 0.5:
        raise ValueError(f"The photos would be only {step:.2f} m apart. Fly higher or lower the front overlap")
    frame = LocalFrame(*area[0])
    drawn = Polygon([frame.to_xy(*p) for p in area]).buffer(0)
    if drawn.is_empty or drawn.area < 1.0:
        raise ValueError("The area has no size: check its corners")
    area_xy = drawn.buffer(v.get("margin") or 0, join_style=2) if v.get("margin") else drawn
    raw = [Polygon([frame.to_xy(*p) for p in nf]).buffer(0) for nf in nofly if len(nf) >= 3]
    keep = [z.buffer(nofly_margin) for z in raw]
    usable = area_xy.difference(unary_union(keep)) if keep else area_xy
    if usable.is_empty:
        raise ValueError("No usable area left after removing no-fly zones")
    h = v.get("heading")
    heading = float(h) % 180.0 if h not in (None, "") else P.auto_heading(drawn)
    zones = P._polys(unary_union(keep)) if keep else []
    router = P.Router(zones)

    def one(hd):
        a_r = affinity.rotate(area_xy, hd, origin=(0, 0))
        n_r = [affinity.rotate(z, hd, origin=(0, 0)) for z in zones]
        rough = (a_r.bounds[2] - a_r.bounds[0]) / spacing
        if rough > 3000:
            raise ValueError("That is more than 3000 lines: fly higher or lower the side overlap")
        return {"area_r": a_r, "nofly_r": n_r, "segs": survey_lines(a_r, n_r, spacing, step),
                "ctx": P.PlanContext(frame, hd, a_r.bounds[0], router)}
    g = one(heading)
    if not g["segs"]:
        raise ValueError("No survey line fits in this area")
    return {**g, "frame": frame, "heading": heading, "step": step, "numbers": n, "nofly_raw": raw,
            "cross": one(heading + 90.0) if v.get("cross") else None,
            "area_m2": drawn.area, "usable_m2": usable.area}


def grid_warnings(v: dict, n: dict, need_more: list[int] = ()) -> list[str]:
    out = []
    if n["too_fast"] and v["trigger"] != "off":
        out.append(f"Too fast for this camera: {v['speed']:g} m/s needs a photo every {n['photo_interval_s']:.1f} s. "
                   f"Fly at {math.floor(n['max_speed'] * 10 + 1e-6) / 10:g} m/s or slower, or photos will be missed")
    if n["side_overlap"] < 0:
        out.append(f"Lines {n['line_spacing_m']:g} m apart leave gaps: each photo covers {n['width_m']:.0f} m")
    elif v.get("line_spacing") and n["side_overlap"] < v["side_overlap"] - 0.5:
        out.append(f"Lines {n['line_spacing_m']:g} m apart give {n['side_overlap']:.0f}% side overlap, not {v['side_overlap']:g}%")
    if v.get("gimbal") is not None and v["gimbal"] > -80:
        out.append("The camera is tilted: overlap and ground detail are worked out for straight down")
    if need_more:
        who = ", ".join(map(str, need_more))
        out.append(f"Drone{'s' if len(need_more) > 1 else ''} {who} can't finish on one battery: "
                   "add drones, fly higher or make the area smaller")
    return out


def grid_preview(area, nofly, v: dict) -> dict:
    """The lines and live numbers before any drone is chosen."""
    g = survey_geometry(area, nofly, v)
    parts = [(g, False)] + ([(g["cross"], True)] if g["cross"] else [])
    lanes, photos, secs = [], 0, 0.0
    for p, crossing in parts:
        prev = None
        for s, up in fly_order(p["segs"], (p["area_r"].bounds[0], p["area_r"].bounds[1])):
            a, b, _, n = _ends(s, up, g["step"], p["ctx"]._from_rot)
            lanes.append([list(a), list(b)])
            photos += n
            secs += leg_time(abs(s.y1 - s.y0), v["speed"])
            if prev:
                secs += leg_time(math.dist(prev, (s.x, s.y0 if up else s.y1)), v["speed"])
            prev = (s.x, s.y1 if up else s.y0)
    n = g["numbers"]
    return {"heading": round(g["heading"], 1), "auto_heading": v.get("heading") in (None, ""), "lanes": lanes,
            "count": len(lanes), "area_m2": round(g["area_m2"]), "usable_m2": round(g["usable_m2"]),
            "info": {**n, "photos": photos, "survey_time_s": round(secs), "area_m2": round(g["area_m2"])},
            "warnings": grid_warnings(v, n)}
