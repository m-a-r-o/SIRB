"""Start and stop simulated fleets from inside swarmctl.

Two engines:
  * "fast": the built-in fake fleet (swarmctl.simulator). No setup, 100+ drones.
  * "sitl": real ArduCopter firmware (ArduPilot SITL), one process per drone.

Simulated drones reach the core exactly like real ones: they send MAVLink to
the core's UDP port, as a WiFi bridge would.
"""
from __future__ import annotations

import asyncio
import atexit
import json
import math
import os
import platform
import shutil
import stat
import subprocess
import threading
import time
import urllib.request
from pathlib import Path

from .sim_process import KillWithUs, end_leftovers
from .simulator import run as run_fast

SITL_PARAMS = Path(__file__).parent / "sitl" / "copter.parm"
EARTH_R = 6378137.0

# ArduPilot publishes SITL builds on its firmware server. Only the Linux path is
# known here, and it has not been verified from this build environment: the
# download reports a clear error if it is wrong, and any URL can be set instead.
DEFAULT_DOWNLOADS = {
    "Linux-x86_64": "https://firmware.ardupilot.org/Copter/stable/SITL_x86_64_linux_gnu/arducopter",
}


def _exe_name():
    return "arducopter.exe" if os.name == "nt" else "arducopter"


def _candidates(user_path: str | None, data_dir: Path) -> list[Path]:
    """Places an ArduCopter SITL build may be."""
    out = []
    if user_path:
        p = Path(user_path).expanduser()
        out.append(p)
        if os.name == "nt":
            out += [p / "build/sitl/bin/arducopter.exe", p / "ArduCopter.exe"]
        out += [p / "build/sitl/bin/arducopter", p / "ArduCopter.elf", p / "arducopter"]
    out += [data_dir / "sitl_bin" / _exe_name(), data_dir / "sitl_bin" / "arducopter"]
    home = Path.home()
    out += [home / "ardupilot/build/sitl/bin/arducopter"]
    if os.name == "nt":
        # Mission Planner's simulation screen keeps its downloaded SITL here
        for docs in (home / "Documents", home / "OneDrive/Documents"):
            folder = docs / "Mission Planner/sitl"
            out += [folder / "ArduCopter.exe", folder / "ArduCopter.elf"]
    return out


def _capture_sitl_log(pipe, path, limit=2 * 1024 * 1024):
    """Drain child output even on disk errors. Keep one bounded console log per instance."""
    with pipe:
        stream = None
        try:
            stream = path.open("wb")
            while chunk := pipe.read1(min(65536, limit)):
                if stream.tell() + len(chunk) > limit:
                    stream.seek(0)
                    stream.truncate()
                stream.write(chunk)
                stream.flush()
        except OSError:
            while pipe.read1(65536):
                pass
        finally:
            if stream:
                stream.close()


class SimManager:
    def __init__(self, core):
        self.core = core
        self.settings_file = core.data_dir / "settings.json"
        try:
            self.settings = json.loads(self.settings_file.read_text())
        except Exception:
            self.settings = {}
        self.engine: str | None = None
        self.count = 0
        self.groups = 0
        self.ctrl = {"speedup": 1.0}
        self.sysids: list[int] = []
        self.run_id = None
        self.task: asyncio.Task | None = None
        self.procs: list[subprocess.Popen] = []
        self.download = {"active": False, "done": 0, "total": 0, "error": ""}
        self.started_at = 0.0
        self._clean = None                  # see connect()
        self._own_links: list[str] = []     # links opened for the simulation, closed with it
        self._lock = asyncio.Lock()         # one start, stop or reset at a time
        self._swept = False
        self._job = KillWithUs()
        atexit.register(self._kill_procs)

    # ------------------------------------------------------------- settings
    def _save(self):
        self.settings_file.write_text(json.dumps(self.settings, indent=1))

    def sitl_binary(self) -> Path | None:
        for p in _candidates(self.settings.get("sitl_path"), self.core.data_dir):
            if p.is_file():
                return p
        return None

    def set_sitl_path(self, path: str):
        self.settings["sitl_path"] = path.strip()
        self._save()

    def status(self) -> dict:
        b = self.sitl_binary()
        key = f"{platform.system()}-{platform.machine()}"
        return {
            "engine": self.engine, "running": self.engine is not None, "count": self.count, "groups": self.groups,
            "speedup": self.ctrl["speedup"], "sysids": self.sysids, "next_sysid": self._first_sysid(),
            "alive": sum(p.poll() is None for p in self.procs) if self.engine == "sitl" else (self.count if self.engine else 0),
            "sitl": {"binary": str(b) if b else None, "path": self.settings.get("sitl_path", ""),
                     "download_url": self.settings.get("sitl_url") or DEFAULT_DOWNLOADS.get(key, ""),
                     "platform": key, "download": self.download},
        }

    # ------------------------------------------------------------- start / stop
    async def _udp_ports(self, dual: bool) -> list[int]:
        """The core's UDP ports the simulator should send to (adds them if missing)."""
        # only links that actually opened: 14550 may be held by another program (e.g. Mission Planner)
        ports = [l.port for l in self.core.links if getattr(l, "kind", "") == "udp" and l.transport is not None]
        if not ports:
            for port, name in ((14550, "WiFi"), (14650, "Sim link"), (0, "Sim link")):
                if any(l.name == name for l in self.core.links):
                    self.core.remove_link(name)
                l = self.core.add_udp(port, name=name)
                try:
                    await self.core.open_link(l)
                except OSError:
                    continue
                if name != "WiFi":
                    self._own_links.append(name)
                ports = [l.transport.get_extra_info("sockname")[1]]
                l.port = ports[0]
                if port != 14550:
                    self.core.event("warn", f"UDP 14550 is in use by another program: simulated drones use port {ports[0]}")
                break
        if dual:
            second = ports[0] + 1
            if second not in ports:
                await self.core.open_link(self.core.add_udp(second, name="Sim link 2"))
                self._own_links.append("Sim link 2")
            return [ports[0], second]
        return [ports[0]]

    def _first_sysid(self) -> int:
        live = [s for s, v in self.core.vehicles.items() if v.connected]
        return (max(live) + 1) if live else 1

    async def start(self, *args, **kw) -> dict:
        async with self._lock:
            return await self._start(*args, **kw)

    async def _start(self, engine: str, count: int, groups: int = 1, speedup: float = 1.0,
                     lat: float = -35.3632, lon: float = 149.1652, dual: bool = False, homes=None) -> dict:
        if self.engine:
            raise ValueError("A simulation is already running. Stop it first.")
        count = int(count)
        groups = max(1, min(int(groups or 1), count))
        if engine == "fast" and not 1 <= count <= 250:
            raise ValueError("Fast simulator: 1 to 250 drones")
        if engine == "sitl" and not 1 <= count <= 30:
            raise ValueError("ArduPilot SITL: 1 to 30 drones (each one is a full autopilot)")
        if homes:
            homes = [(float(a), float(b)) for a, b in homes]
            if len(homes) != count:
                raise ValueError(f"{len(homes)} launch spots for {count} drones: place one spot per drone")
            for i, a in enumerate(homes):
                for b in homes[:i]:
                    if math.hypot((a[0] - b[0]) * 111320, (a[1] - b[1]) * 111320 * math.cos(math.radians(a[0]))) < 2.0:
                        raise ValueError("Two launch spots are closer than 2 m")
            lat, lon = homes[0]
        if not self._swept:                 # before numbering: leftovers would push the new drones to higher IDs
            await self._sweep()
        first = self._first_sysid()
        if first + count - 1 > 250:
            raise ValueError("Not enough free system IDs")
        self.ctrl = {"speedup": float(speedup)}
        ports = await self._udp_ports(dual and engine == "fast")
        self.sysids = list(range(first, first + count))
        # forget any disconnected drones left over from an earlier run with these IDs
        self.core.forget([s for s in self.sysids if s in self.core.vehicles])
        if engine == "fast":
            addrs = [("127.0.0.1", p) for p in ports]
            self.task = asyncio.create_task(run_fast(count, addrs, lat, lon, speedup, start_sysid=first, ctrl=self.ctrl,
                                                     homes=homes))
        elif engine == "sitl":
            binary = self.sitl_binary()
            if not binary:
                raise ValueError("No ArduCopter SITL found. Set its location or download it in the Simulate tab.")
            try:
                self._spawn_sitl(binary, count, first, speedup, lat, lon, ports[0], homes)
            except Exception:               # some may have started: never leave them flying around
                await self._stop()
                raise
        else:
            raise ValueError(f"Unknown simulator {engine}")
        self.engine, self.count, self.groups = engine, count, groups
        self.settings["sim_ids"] = self.sysids      # still there at the next launch if SIRB is closed abruptly
        self._save()
        self.started_at = time.monotonic()
        self.run_id = run = object()         # a late task from an earlier run must not touch this one
        asyncio.ensure_future(self._assign_groups(run))
        self.core.event("info", f"Simulation started: {count} {'ArduPilot SITL' if engine == 'sitl' else 'fast'} drone(s), "
                                f"{groups} swarm(s), {speedup:g}× speed")
        return self.status()

    def _clear_memory(self, eeprom: Path):
        """Parameters, missions and fences of an earlier run. Kept, they would block or misdirect the next one."""
        try:
            eeprom.unlink(missing_ok=True)
        except OSError as e:
            self.core.event("warn", f"Could not clear {eeprom}: {e}")

    def _spawn_sitl(self, binary: Path, count: int, first: int, speedup: float, lat: float, lon: float, port: int,
                    homes=None):
        if os.name != "nt" and not os.access(binary, os.X_OK):
            binary.chmod(binary.stat().st_mode | stat.S_IEXEC)
        base = self.core.data_dir / "sitl"
        flags = subprocess.CREATE_NO_WINDOW if os.name == "nt" else 0
        for i in range(count):
            sysid = first + i
            if homes:
                hlat, hlon = homes[i]
            else:
                north, east = -(i // 10) * 6.0, (i % 10) * 6.0
                hlat = lat + math.degrees(north / EARTH_R)
                hlon = lon + math.degrees(east / (EARTH_R * math.cos(math.radians(lat))))
            wd = base / f"drone{sysid}"
            wd.mkdir(parents=True, exist_ok=True)
            self._clear_memory(wd / "eeprom.bin")
            extra = wd / "swarm.parm"
            extra.write_text(f"SYSID_THISMAV {sysid}\nSIM_SPEEDUP {speedup:g}\n")
            cmd = [str(binary), "--model", "+", "--speedup", f"{speedup:g}", "--instance", str(sysid - 1),
                   "--home", f"{hlat},{hlon},100,0", "--defaults", f"{SITL_PARAMS},{extra}",
                   "--sysid", str(sysid), "--wipe", "--serial0", f"udpclient:127.0.0.1:{port}"]
            child = subprocess.Popen(cmd, cwd=wd, stdout=subprocess.PIPE,
                                     stderr=subprocess.STDOUT, creationflags=flags)
            self.procs.append(child)
            self._job.add(child)
            threading.Thread(target=_capture_sitl_log, args=(child.stdout, wd / "sitl.log"),
                             daemon=True).start()

    async def _assign_groups(self, run=None):
        """Once the drones show up, split them into the requested number of swarms."""
        deadline = time.monotonic() + (90 if self.engine == "sitl" else 15)
        while time.monotonic() < deadline and self.engine and getattr(self, "run_id", None) is run:
            if all(s in self.core.vehicles for s in self.sysids):
                break
            await asyncio.sleep(0.5)
        if getattr(self, "run_id", None) is not run:
            return
        found = [s for s in self.sysids if s in self.core.vehicles]
        if self.engine == "sitl" and len(found) < len(self.sysids):
            for s in self.sysids:
                if s not in found:
                    self.core.event("error", f"SITL drone {s} did not start: {self.sitl_problem(s) or 'no reply'}")
        if not found or not self.engine:
            if self.engine and self.engine != "sitl":
                self.core.event("error", "Simulated drones did not appear.")
            return
        size = math.ceil(len(found) / self.groups)
        for k in range(self.groups):
            chunk = found[k * size:(k + 1) * size]
            if chunk and self.groups > 1:
                self.core.set_group(chunk, f"Swarm {k + 1}")

    def sitl_problem(self, sysid: int) -> str:
        """Last error line from a SITL instance's log, if any."""
        log = self.core.data_dir / "sitl" / f"drone{sysid}" / "sitl.log"
        try:
            with log.open("rb") as f:
                f.seek(max(0, f.seek(0, os.SEEK_END) - 32768))
                lines = f.read().decode(errors="replace").splitlines()
        except Exception:
            return ""
        for line in reversed(lines):
            if "PANIC" in line or "rror" in line:
                return line.strip()[:200]
        return ""

    async def set_speed(self, speedup: float):
        speedup = float(speedup)
        if not 0.1 <= speedup <= 20:
            raise ValueError("Speed must be between 0.1× and 20×")
        self.ctrl["speedup"] = speedup
        if self.engine == "sitl":
            await asyncio.gather(*(self.core.param_set(s, "SIM_SPEEDUP", speedup) for s in self.sysids
                                   if s in self.core.vehicles))
        self.core.event("info", f"Simulation speed {speedup:g}×")
        return self.status()

    def _kill_procs(self):
        for p in self.procs:
            if p.poll() is None:
                p.terminate()
        for p in self.procs:
            try:
                p.wait(3)
            except Exception:
                p.kill()
        self.procs = []

    # ------------------------------------------------------------- clearing up
    def connect(self, routes, flight, behaviors, tasks):
        """The parts that hold something about drones, cleared together with a simulated one."""
        async def clean(ids, plans):
            routes.forget(ids)
            flight.forget(ids)
            await behaviors.forget(ids)
            tasks.forget(ids, plans)
        self._clean = clean

    async def _remove(self, ids, plans: bool = False):
        """Forget drones everywhere: formations, moves, running plans, then the fleet itself.
        With `plans`, delete the plans made for simulated drones too."""
        ids = set(ids)
        if self._clean:
            try:
                await self._clean(ids, plans)
            except Exception as e:          # must not keep the drones on screen
                self.core.event("error", f"Clearing the simulation: {type(e).__name__}: {e}")
        if ids:
            self.core.forget(sorted(ids))

    async def sweep(self):
        """At launch: end what an earlier SIRB that was closed abruptly left running."""
        async with self._lock:
            if not self._swept and not self.engine:
                await self._sweep()

    async def _sweep(self, plans: bool = False) -> set[int]:
        found, problems = await asyncio.get_running_loop().run_in_executor(
            None, end_leftovers, self.core.data_dir / "sitl", {p.pid for p in self.procs})
        self._swept = not problems
        for p in problems:
            self.core.event("warn", p[:1].upper() + p[1:])
        # a real drone may use the same number: only drop what was heard from this computer
        ids = {s for s in found | set(self.settings.get("sim_ids") or []) if self.core.only_local(s)}
        await self._remove(ids, plans)
        if self.settings.pop("sim_ids", None):
            self._save()
        if found:
            self.core.event("info", f"Ended {len(found)} simulated drone(s) left running from an earlier session")
        return ids

    async def reset(self) -> dict:
        """Back to a clean slate: no simulated drones, nor their plans, groups, formations or autopilot
        memory. Real drones are not touched."""
        async with self._lock:
            before = set(self.sysids)
            await self._stop(plans=True)
            before |= await self._sweep(plans=True)
            # simulated drones that are long gone, e.g. a simulator outside SIRB that was closed
            gone = {s for s, v in self.core.vehicles.items() if not v.connected and self.core.routes.get(s)
                    and self.core.only_local(s)}
            await self._remove(gone, plans=True)
            for f in (self.core.data_dir / "sitl").glob("drone*/eeprom.bin"):
                self._clear_memory(f)
            outside = sorted(s for s in self.core.vehicles if self.core.routes.get(s) and self.core.only_local(s))
            if outside:
                self.core.event("warn", f"Drone(s) {', '.join(map(str, outside))} come from another program on this "
                                        "computer (another simulator or Mission Planner). Close it to remove them")
            self.core.event("info", "Simulation reset")
            return dict(self.status(), removed=sorted(before | gone), outside=outside)

    async def stop(self) -> dict:
        async with self._lock:
            return await self._stop()

    async def _stop(self, plans: bool = False) -> dict:
        ids = list(self.sysids)
        await self._remove(ids, plans)      # first, while formations can still put the speeds back
        if self.task:
            self.task.cancel()
            try:
                await self.task
            except (asyncio.CancelledError, Exception):
                pass
            self.task = None
        await asyncio.get_running_loop().run_in_executor(None, self._kill_procs)
        if ids:
            self.core.forget(ids)           # again: some may have been heard while stopping
            self.core.event("info", f"Simulation stopped, {len(ids)} simulated drone(s) removed")
        for name in self._own_links:
            self.core.remove_link(name)
        self._own_links = []
        self.engine, self.count, self.sysids, self.run_id = None, 0, [], None
        if self.settings.pop("sim_ids", None):
            self._save()
        return self.status()

    # ------------------------------------------------------------- download
    async def download_sitl(self, url: str | None = None) -> dict:
        url = (url or self.status()["sitl"]["download_url"]).strip()
        if not url:
            raise ValueError("No download is known for this computer. Point swarmctl at an ArduCopter SITL build instead.")
        if self.download["active"]:
            raise ValueError("Already downloading")
        self.settings["sitl_url"] = url
        self._save()
        dest = self.core.data_dir / "sitl_bin" / _exe_name()
        dest.parent.mkdir(parents=True, exist_ok=True)
        self.download = {"active": True, "done": 0, "total": 0, "error": ""}

        def fetch():
            tmp = dest.with_suffix(".part")
            with urllib.request.urlopen(url, timeout=30) as r, open(tmp, "wb") as f:
                self.download["total"] = int(r.headers.get("Content-Length") or 0)
                while True:
                    chunk = r.read(1 << 16)
                    if not chunk:
                        break
                    f.write(chunk)
                    self.download["done"] += len(chunk)
            if self.download["done"] < 100_000:
                raise RuntimeError("download too small to be an ArduCopter build")
            shutil.move(str(tmp), dest)
            if os.name != "nt":
                dest.chmod(dest.stat().st_mode | stat.S_IEXEC)

        try:
            await asyncio.get_running_loop().run_in_executor(None, fetch)
            self.core.event("info", f"Downloaded ArduCopter SITL to {dest}")
        except Exception as e:
            self.download["error"] = str(e)
            self.core.event("error", f"SITL download failed: {e}")
        finally:
            self.download["active"] = False
        return self.status()
