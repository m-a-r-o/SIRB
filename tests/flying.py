"""Shared by the photo flight tests: a fleet (Fast simulator or real ArduCopter SITL) with the whole SIRB
engine on it, and what the photos say afterwards."""
import asyncio
import math
import os
import subprocess
import tempfile
from collections import defaultdict
from pathlib import Path

from swarmctl.behaviors import BehaviorEngine
from swarmctl.core import Core
from swarmctl.flight import Flight
from swarmctl.geo import LocalFrame
from swarmctl.missions import load_plugins
from swarmctl.photos import Photos
from swarmctl.route import Routes
from swarmctl.safety import Safety
from swarmctl.sim_manager import SimManager
from swarmctl.tasks import TaskEngine

HOME = (-35.3632, 149.1652)
F = LocalFrame(*HOME)
SITL = os.environ.get("ARDUPILOT_DIR")
CAMERA = dict(sensor_w=13.2, sensor_h=8.8, image_w=5472, image_h=3648, focal=8.8, min_interval=2)


def ll(pts):
    return [F.to_ll(*p) for p in pts]


async def wait_for(cond, timeout, step=0.1):
    loop = asyncio.get_running_loop()
    end = loop.time() + timeout
    while loop.time() < end:
        if cond():
            return True
        await asyncio.sleep(step)
    return cond()


class Rig:
    def __init__(self, engine="fast", count=1, speedup=5.0, base=None, params=""):
        self.engine, self.count, self.speedup, self.params = engine, count, speedup, params
        self.base = base

    async def __aenter__(self):
        load_plugins()
        self.core = Core(tempfile.mkdtemp())
        self.core.add_udp(0, "127.0.0.1", name="WiFi")
        self.safety = Safety(self.core)
        self.tasks = TaskEngine(self.core, self.safety)
        self.photos = Photos(self.core, self.safety, self.tasks)
        self.behaviors = BehaviorEngine(self.core, self.safety)
        self.flight = Flight(self.core, self.behaviors)
        self.routes = Routes(self.core, self.safety, self.tasks, self.behaviors, self.flight)
        self.sim = SimManager(self.core)
        await self.core.start()
        port = self.core.links[0].transport.get_extra_info("sockname")[1]
        self.core.links[0].port = port
        await self.tasks.start()
        homes = [F.to_ll(6.0 * i, 0) for i in range(self.count)]
        if self.engine == "sitl":
            self.sim.set_sitl_path(SITL)
            if self.base is not None:              # several fleets can run side by side
                self.sim._first_sysid = lambda: self.base + 1
        await self.sim.start(self.engine, self.count, 1, self.speedup, homes=homes)
        self.ids = list(self.sim.sysids)
        ok = await wait_for(lambda: all(s in self.core.vehicles and self.v(s).home and not self.v(s).launch_problem()
                                        for s in self.ids), 100 if self.engine == "sitl" else 15)
        assert ok, {s: (v.launch_problem(), v.texts[-1:]) for s, v in self.core.vehicles.items()}
        if self.engine == "sitl":                  # the position estimate can drop out once while it settles
            quiet = 0
            for _ in range(200):
                await asyncio.sleep(0.25)
                quiet = quiet + 1 if not any(self.v(s).launch_problem() for s in self.ids) else 0
                if quiet > 24:
                    break
        return self

    async def __aexit__(self, *_):
        for r in self.behaviors.active():
            await self.behaviors.stop(r.id)
        await self.sim.stop()
        await self.core.stop()

    def sticks_centred(self):
        """An RC transmitter with its sticks in the middle, so LOITER holds its height in SITL as it does in the field.
        The throttle is down until the motors run: ArduPilot won't arm otherwise."""
        from pymavlink.dialects.v20 import ardupilotmega as mavlink

        async def send():
            while True:
                for s in self.ids:
                    self.core.send(s, mavlink.MAVLink_rc_channels_override_message(s, 1, 1500, 1500, 1500 if self.v(s).armed else 1000, 1500, 0, 0, 0, 0))
                await asyncio.sleep(0.05)
        self.core._tasks.append(asyncio.create_task(send()))

    def cut_link(self, s):
        """No packets either way for one drone. Returns a function that brings the link back."""
        hear, send = self.core._on_message, self.core.send
        link = self.core.links[0]
        cb = next(k for k, v in vars(link).items() if v == hear)
        setattr(link, cb, lambda l, remote, msg: None if msg.get_srcSystem() == s else hear(l, remote, msg))
        self.core.send = lambda sysid, msg, **k: False if sysid == s else send(sysid, msg, **k)

        def back():
            setattr(link, cb, hear)
            self.core.send = send
        return back

    def v(self, s):
        return self.core.vehicles[s]

    def plan(self, area, nofly=(), drones=None, launch=None, **params):
        drones = drones or self.ids
        return self.tasks.plan(kind="split" if len(drones) > 1 else "individual", mission_type="Photo grid",
                               params={"camera": CAMERA, **params}, area=ll(area), nofly=[ll(n) for n in nofly],
                               drones=drones, launch=launch or {"takeoff": "gap", "gap_s": 2, "landing": "finish"})

    def route(self, points, *, slots=None, drones=None, nofly=(), **params):
        """points: (x, y) or (x, y, {alt, speed, wait, actions}). The first drone leads; the rest fly a V."""
        drones = drones or self.ids
        pts = []
        for p in points:
            lat, lon = F.to_ll(*p[:2])
            pts.append({"lat": lat, "lon": lon, **(p[2] if len(p) > 2 else {})})
        slots = slots or {s: [(8 if i % 2 else -8) * (i // 2 + 1), -8 * (i // 2 + 1), 0] for i, s in enumerate(drones[1:])}
        return self.tasks.plan(kind="route", mission_type="Waypoints", area=[], nofly=[ll(n) for n in nofly], drones=drones,
                               params={"points": pts, "offsets": slots, "altitude": 20, "speed": 5, **params},
                               launch={"takeoff": "gap", "gap_s": 1})

    async def write(self, L):
        res = await self.tasks.upload(L.id)
        assert all(r == "ok" for r in res.values()), res

    async def fly(self, L, timeout=300):
        await self.write(L)
        await self.tasks.launch(L.id)
        await self.finish(L, timeout)

    async def finish(self, L, timeout=300):
        done = await wait_for(lambda: L.status == "done", timeout)
        assert done, {s: (self.v(s).task_state, self.v(s).excluded, self.v(s).mode_name, self.v(s).mission_seq,
                          self.v(s).texts[-2:]) for s in self.ids}
        assert not any(self.v(s).excluded for s in L.drones), {s: self.v(s).excluded for s in L.drones}


def survey_lines(L):
    """[(drone, lane, start xy, end xy)]"""
    out = []
    for s, items in L.missions.items():
        by = defaultdict(list)
        for it in items:
            if it.lane is not None:
                by[it.lane].append(F.to_xy(it.lat, it.lon))
        out += [(s, k, a, b) for k, (a, b) in by.items()]
    return out


def measure(L, photos):
    """Match the photos each drone reported to its survey lines. `photos` is {drone: [(x, y)]} in the order taken.
    Returns per-line spacings and anything that does not belong."""
    step = L.info["photo_step"]
    res = {"spacing": [], "stray": [], "short": [], "lines": 0, "photos": 0, "off_line": 0.0}
    for s, lane, a, b in survey_lines(L):
        length = math.dist(a, b)
        ux, uy = (b[0] - a[0]) / length, (b[1] - a[1]) / length
        # photos taken while flying this line: near it, and in order along it
        on = [(ux * (x - a[0]) + uy * (y - a[1]), abs(-uy * (x - a[0]) + ux * (y - a[1]))) for x, y in photos[s][lane]]
        res["lines"] += 1
        res["photos"] += len(on)
        along = [t for t, _ in on]
        res["spacing"] += [q - p for p, q in zip(along, along[1:])]
        res["off_line"] = max([res["off_line"], *(d for _, d in on)])
        # the first photo is at the start; the last no more than one spacing (and the tail) from the end
        if not on or along[0] > 3 or length - along[-1] > step * 1.3 + 3:
            res["short"].append((s, lane, [round(t, 1) for t in along], round(length, 1)))
    return res


def split_by_lane(L, v, seqs):
    """Group a drone's photos by the survey line it was flying. seqs: the mission item at each photo."""
    items = L.missions[v.sysid]
    by, stray = defaultdict(list), []
    for (key, lat, lon, alt, _), seq in zip(v.photos, seqs):
        it = items[seq - 1] if 1 <= seq <= len(items) else None
        (by[it.lane] if it is not None and it.lane is not None else stray).append(F.to_xy(lat, lon))
    return by, stray


def assign(L, v):
    """Group photos by nearest survey line in flying order, without trusting telemetry timing: each photo goes to
    the line it is on (within 4 m and between its ends). A photo on no line is a stray."""
    lines = [(k, a, b) for s, k, a, b in survey_lines(L) if s == v.sysid]
    by, stray, i = defaultdict(list), [], 0
    for _, lat, lon, *_ in v.photos:
        p = F.to_xy(lat, lon)
        for j in range(i, len(lines)):
            k, a, b = lines[j]
            n = math.dist(a, b)
            ux, uy = (b[0] - a[0]) / n, (b[1] - a[1]) / n
            t, d = ux * (p[0] - a[0]) + uy * (p[1] - a[1]), abs(-uy * (p[0] - a[0]) + ux * (p[1] - a[1]))
            if -4 <= t <= n + 4 and d <= 4 and (not by[k] or t > by[k][-1][2]):
                by[k].append((*p, t))
                i = j
                break
        else:
            stray.append(p)
    return defaultdict(list, {k: [(x, y) for x, y, _ in v_] for k, v_ in by.items()}), stray


def report(L, rig):
    photos, strays = {}, []
    for s in L.drones:
        photos[s], st = assign(L, rig.v(s))
        strays += [(s, *map(round, p)) for p in st]
    r = measure(L, photos)
    r["stray"] = strays
    return r
