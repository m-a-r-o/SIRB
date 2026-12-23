"""Cameras in flight: count the photos drones report, stop and restart them round a pause, stop them on
the way home, and check before launch that each drone's camera is set up in ArduPilot.

ArduPilot forgets some things when AUTO is entered again (the speed and the point being looked at), and
its photo trigger keeps running in LOITER and RTL, so SIRB puts each one right itself.
"""
from __future__ import annotations

import asyncio
import math
import time

from . import commands as cmds
from .geo import LocalFrame, distance_m
from .vehicle import AUTO, LAND, RTL

SPEED, PHOTO_DIST, PHOTO_TIME, PHOTO_TIME_STOP = 178, 206, 2000, 2001
LOOK, LOOK_NONE, LOOK_OLD = 195, 197, 201
CAMERA_COMMANDS = {c.id for c in cmds.CATALOGUE.values() if c.needs in ("camera", "video")}
STOPPED_MPS = 0.5
OFF_LINE_M = 3.0           # moved further than this while paused: the line is flown again from its start


def state_at(items, seq: int) -> dict:
    """What the commands before mission item `seq` have left switched on. Items are numbered from 1."""
    st = {"dist": 0.0, "time": None, "speed": None, "look": None}
    for it in items[:max(0, seq - 1)]:
        if it.command == PHOTO_DIST:
            st["dist"] = it.p1
        elif it.command == PHOTO_TIME:
            single = it.p3 == 1 or (it.p3 == 0 and it.p2 == 0)
            if not single:
                st["time"] = (it.p1, it.p2, it.p3, it.p4)
        elif it.command == PHOTO_TIME_STOP:
            st["time"] = None
        elif it.command == SPEED and it.p1 in (0, 1) and it.p2 > 0:
            st["speed"] = it.p2
        elif it.command in (LOOK, LOOK_OLD):
            st["look"] = (it.command, it.p1, it.lat, it.lon, it.alt) if it.lat or it.lon else None
        elif it.command == LOOK_NONE:
            st["look"] = None
    return st


def off_line(items, seq: int, lat: float, lon: float) -> int | None:
    """When the drone is away from the survey line it was flying: the item that starts that line."""
    if not 2 <= seq <= len(items):
        return None
    it = items[seq - 1]
    if it.kind != "lane":
        return None
    start = next((n for n in range(seq - 1, 0, -1) if items[n - 1].kind == "lane"), None)
    if start is None or items[start - 1].lane != it.lane:
        return None
    a = items[start - 1]
    f = LocalFrame(a.lat, a.lon)
    bx, by = f.to_xy(it.lat, it.lon)
    px, py = f.to_xy(lat, lon)
    L2 = bx * bx + by * by
    t = max(0.0, min(1.0, (px * bx + py * by) / L2)) if L2 else 0.0
    return start if math.hypot(px - t * bx, py - t * by) > OFF_LINE_M else None


class Photos:
    def __init__(self, core, safety, tasks=None):
        self.core, self.tasks = core, tasks
        core.listeners.append(self._on_message)
        core.mode_listeners.append(self._on_mode)
        safety.hooks_pause.append(self._on_pause)
        safety.before_resume.append(self._before_resume)
        safety.hooks_recall.append(self._on_recall)
        self._jobs: dict[int, asyncio.Task] = {}

    # ------------------------------------------------------------ what was photographed
    def _on_message(self, v, m):
        if m.get_type() != "CAMERA_FEEDBACK":
            return
        key = (m.time_usec, m.img_idx)             # the same report can arrive on two links
        if any(p[0] == key for p in v.photos[-10:]):
            return
        v.photos.append((key, m.lat / 1e7, m.lng / 1e7, round(m.alt_rel, 1), time.monotonic()))
        del v.photos[:-20000]

    # ------------------------------------------------------------ helpers
    def _items(self, v):
        L = self.tasks.layers.get(v.task) if self.tasks and v.task else None
        return L.missions.get(v.sysid) if L else None

    def _uses_photos(self, items) -> bool:
        return any(it.command in (PHOTO_DIST, PHOTO_TIME) for it in items or [])

    async def stop(self, sysid: int) -> bool:
        a = await self.core.command(sysid, PHOTO_DIST, 0, 0, 0)
        b = await self.core.command(sysid, PHOTO_TIME_STOP, 0)
        return a == 0 and b == 0

    def _run(self, sysid: int, coro):
        old = self._jobs.pop(sysid, None)
        if old and not old.done():
            old.cancel()
        self._jobs[sysid] = asyncio.ensure_future(coro)

    # ------------------------------------------------------------ pause, resume, home
    def _on_pause(self, ids):
        for s in ids:
            v = self.core.vehicles[s]
            if v.paused and v.paused_from == AUTO and self._uses_photos(self._items(v)):
                self._run(s, self._stop_when_still(v))

    async def _stop_when_still(self, v):
        """Photos carry on while the drone brakes, so there is no gap, then stop."""
        end = time.monotonic() + 10
        while v.paused and time.monotonic() < end and math.hypot(v.vx, v.vy) > STOPPED_MPS:
            await asyncio.sleep(0.2)
        if v.paused and not await self.stop(v.sysid):
            self.core.event("warn", "Photos may still be running: the camera did not confirm the stop", v.sysid)

    async def _before_resume(self, v):
        """Just before AUTO is entered again. Returns what to do just after it."""
        items = self._items(v)
        if not items or v.paused_from != AUTO or not v.airborne:
            return None
        job = self._jobs.pop(v.sysid, None)
        if job and not job.done():
            job.cancel()
        seq = v.mission_seq
        back = off_line(items, seq, v.lat, v.lon) if v.lat is not None else None
        if back:
            if await self.core.set_current(v.sysid, back):
                self.core.event("info", "Moved while paused: flying this survey line again from its start", v.sysid)
                seq = back
            else:
                self.core.event("warn", "Could not go back to the start of the survey line: check it for gaps", v.sysid)
        st = state_at(items, seq)
        # Photos go back on before it moves, so a slow link leaves no gap. One is taken where it
        # hovers, because stopping makes ArduPilot forget where the last photo was.
        shooting = 0
        if st["time"]:
            shooting = await self.core.command(v.sysid, PHOTO_TIME, *st["time"])
        elif st["dist"] > 0:
            shooting = await self.core.command(v.sysid, PHOTO_DIST, st["dist"], 0, 1)
        if shooting != 0:
            self.core.event("warn", "The camera did not confirm that photos are back on: check this line for gaps", v.sysid)

        async def after():
            c, s = self.core, v.sysid
            ok = True
            if st["speed"]:
                ok = await c.set_speed(s, st["speed"])
            if st["look"]:
                cid, p1, lat, lon, alt = st["look"]
                await c.command(s, cid, p1, 0, 0, 0, lat, lon, alt)
            if not ok:
                c.event("warn", "Resumed, but the drone did not confirm its speed", s)
        return after

    def _on_recall(self, ids):
        for s in ids:
            v = self.core.vehicles[s]
            if v.task and self._uses_photos(self._items(v)) or v.sirb_photos:
                self._run(s, self.stop(s))

    def _on_mode(self, v, old, new, external):
        if external and new in (RTL, LAND) and (self._uses_photos(self._items(v)) or v.sirb_photos):
            self._run(v.sysid, self.stop(v.sysid))     # a failsafe took it home: this does not steer it


# --------------------------------------------------------------------------- camera set-up
class _Params:
    """Reads each parameter once."""

    def __init__(self, core, sysid):
        self.core, self.sysid, self.got = core, sysid, {}

    async def get(self, *names):
        todo = [n for n in names if n not in self.got]
        vals = await asyncio.gather(*(self.core.param_get(self.sysid, n, retries=2) for n in todo))
        self.got.update(zip(todo, vals))
        return [self.got[n] for n in names]


async def setup_problems(core, sysid: int, items, *, guided: bool = False) -> list[str]:
    """What is missing in ArduPilot for these mission items to work on this drone."""
    needs: dict[str, list] = {}
    for it in items:
        c = cmds.CATALOGUE.get(it.command)
        if c and c.needs:
            needs.setdefault(c.needs, []).append(it)
    if not needs:
        return []
    p, out = _Params(core, sysid), []
    if "camera" in needs or "video" in needs:
        (kind,) = await p.get("CAM1_TYPE")
        if kind is None:
            out.append("The camera settings did not answer (CAM1_TYPE). It needs ArduCopter 4.4 or newer and a link")
        elif kind == 0:
            out.append("No camera is set up: CAM1_TYPE is 0. Use 1 for a servo trigger, 2 for a relay, or 4 to 7 for a "
                       "gimbal, MAVLink or script camera, then restart the drone")
        else:
            if kind == 1:
                fn = await p.get(*(f"SERVO{n}_FUNCTION" for n in range(1, 17)))
                if 10 not in fn:
                    out.append("The camera trigger has no output: set SERVOx_FUNCTION to 10 on the output it is wired to")
            elif kind == 2:
                fn = await p.get(*(f"RELAY{n}_FUNCTION" for n in range(1, 7)))
                pins = await p.get(*(f"RELAY{n}_PIN" for n in range(1, 7)))
                if not any(f == 4 and pin is not None and pin >= 0 for f, pin in zip(fn, pins)):
                    out.append("The camera relay has no output: set RELAYx_FUNCTION to 4 and RELAYx_PIN to its pin")
            elif kind == 4:
                (mount,) = await p.get("MNT1_TYPE")
                if not mount:
                    out.append("The camera is on a gimbal (CAM1_TYPE 4) but no gimbal is set up: set MNT1_TYPE")
            if "video" in needs and kind not in (4, 6, 7):
                out.append(f"This camera type (CAM1_TYPE {kind:g}) can only take photos: video, zoom, focus and lens need type 4, 6 or 7")
            (gap,) = await p.get("CAM1_INTRVAL_MIN")
            speed = None
            for it in items:
                if it.command == SPEED and it.p2 > 0:
                    speed = it.p2
                every = it.p2 if it.command == PHOTO_TIME else it.p1 / speed if it.command == PHOTO_DIST and speed else 0
                if gap and every and every < gap - 1e-3:
                    out.append(f"Photos are planned every {every:.1f} s but CAM1_INTRVAL_MIN allows one every {gap:g} s: "
                               "fly slower or lower that setting")
                    break
            if any(it.command == PHOTO_DIST and it.p1 > 0 for it in items):
                roll, auto = await p.get("CAM_MAX_ROLL", "CAM_AUTO_ONLY")
                if guided and auto:
                    out.append("CAM_AUTO_ONLY is 1: followers fly in GUIDED, so their photos would not fire. Set it to 0")
    if "gimbal" in needs:
        (mount,) = await p.get("MNT1_TYPE")
        if not mount:
            out.append("No gimbal is set up: set MNT1_TYPE, then restart the drone")
    for n in sorted({int(it.p1) for it in needs.get("servo", [])}):
        (fn,) = await p.get(f"SERVO{n}_FUNCTION")
        if fn is None:
            out.append(f"Servo output {n} does not exist on this drone")
        elif int(fn) not in SERVO_FREE:
            out.append(f"Servo output {n} is already used (SERVO{n}_FUNCTION {fn:g}): choose another, or set it to 0")
    for n in sorted({int(it.p1) + 1 for it in needs.get("relay", [])}):
        fn, pin = await p.get(f"RELAY{n}_FUNCTION", f"RELAY{n}_PIN")
        if fn != 1 or pin is None or pin < 0:
            out.append(f"Relay {n - 1} is not set up: set RELAY{n}_FUNCTION to 1 and RELAY{n}_PIN to its pin")
    return out


# SERVOx_FUNCTION values ArduPilot lets a mission move: disabled, RC pass-through, sprayer, gripper, RCIN
SERVO_FREE = {0, 1, 22, 23, 28, *range(51, 67), *range(140, 156)}


def track(v, since: float = 0.0) -> list[tuple[float, float]]:
    return [(p[1], p[2]) for p in v.photos if p[4] >= since]


def spacings(v, since: float = 0.0) -> list[float]:
    pts = track(v, since)
    return [distance_m(*a, *b) for a, b in zip(pts, pts[1:])]
