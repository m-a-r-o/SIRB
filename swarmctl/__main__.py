"""swarmctl: ground control for ArduPilot copter swarms.

Double-click the program (or run `swarmctl`) and it opens in its own window.
Simulations can be started from the Simulate tab, or from the command line:

  swarmctl --sim 5                         # 5 fast simulated drones
  swarmctl --sim 5 --sim-dual              # each on two links
  swarmctl --udp 14550                     # WiFi bridges / SITL sending to port 14550
  swarmctl --serial COM5 --serial COM6:115200 --udp 14550
"""
from __future__ import annotations

import argparse

from swarmctl import __version__
import asyncio
import logging
import os
import shutil
import subprocess
import sys
import webbrowser
from pathlib import Path

from .behaviors import BehaviorEngine
from .connections import Connections
from .core import Core
from .flight import Flight
from .missions import load_plugins
from .photos import Photos
from .route import Routes
from .safety import Safety
from .server import Server
from .sim_manager import SimManager
from .tasks import TaskEngine

DEFAULT_DATA = Path.home() / "swarmctl"


def parse_args(argv=None):
    ap = argparse.ArgumentParser(prog="swarmctl", description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--udp", type=int, action="append", default=[], help="Extra UDP port to listen on (repeatable)")
    ap.add_argument("--serial", action="append", default=[], help="Serial radio DEVICE[:BAUD] (repeatable)")
    ap.add_argument("--tcp", action="append", default=[], help="TCP connection HOST[:PORT], e.g. a DroneBridge on 5760")
    ap.add_argument("--sim", type=int, default=0, help="Start N fast simulated drones")
    ap.add_argument("--sim-dual", action="store_true", help="Simulated drones use two links each")
    ap.add_argument("--sim-speedup", type=float, default=1.0)
    ap.add_argument("--sim-groups", type=int, default=1, help="Split simulated drones into N swarms")
    ap.add_argument("--sim-lat", type=float, default=-35.3632)
    ap.add_argument("--sim-lon", type=float, default=149.1652)
    ap.add_argument("--http-port", type=int, default=8080)
    ap.add_argument("--host", default="127.0.0.1", help="Web UI address (0.0.0.0 to open it to your network)")
    ap.add_argument("--plugins", action="append", default=[], help="Extra folder of mission plugins")
    ap.add_argument("--data", default=str(DEFAULT_DATA), help="Folder for settings, fleet registry, plans and plugins")
    ap.add_argument("--version", action="version", version=f"swarmctl {__version__}")
    ap.add_argument("--no-window", action="store_true", help="Don't open a window (headless / server use)")
    ap.add_argument("--browser", action="store_true", help="Open in a normal browser tab instead of an app window")
    ap.add_argument("-v", "--verbose", action="store_true")
    return ap.parse_args(argv)


def _find_app_browser() -> str | None:
    """Edge or Chrome can show a page as a plain app window (no tabs or address bar)."""
    names = ["msedge", "chrome", "google-chrome", "google-chrome-stable", "chromium", "chromium-browser", "brave-browser"]
    for n in names:
        p = shutil.which(n)
        if p:
            return p
    candidates = []
    if os.name == "nt":
        for base in (os.environ.get("PROGRAMFILES(X86)", ""), os.environ.get("PROGRAMFILES", ""), os.environ.get("LOCALAPPDATA", "")):
            candidates += [Path(base) / "Microsoft/Edge/Application/msedge.exe", Path(base) / "Google/Chrome/Application/chrome.exe"]
    elif sys.platform == "darwin":
        candidates += [Path("/Applications/Google Chrome.app/Contents/MacOS/Google Chrome"),
                       Path("/Applications/Microsoft Edge.app/Contents/MacOS/Microsoft Edge")]
    for c in candidates:
        if c.is_file():
            return str(c)
    return None


def open_window(url: str, data_dir: Path, plain_browser: bool = False):
    exe = None if plain_browser else _find_app_browser()
    if exe:
        try:
            subprocess.Popen([exe, f"--app={url}", "--new-window", f"--user-data-dir={data_dir / 'window'}",
                              "--window-size=1500,920", "--no-first-run", "--no-default-browser-check"],
                             stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
            return
        except Exception:
            pass
    webbrowser.open(url)


async def amain(a):
    data = Path(a.data).expanduser()
    data.mkdir(parents=True, exist_ok=True)
    (data / "plugins").mkdir(exist_ok=True)
    load_plugins([str(data / "plugins")] + a.plugins)

    core = Core(data)
    # saved connections (Connections dialog) plus any given on the command line for this run
    cli = [{"kind": "udp", "port": p} for p in a.udp]
    for spec in a.serial:
        dev, sep, baud = spec.rpartition(":")
        if not sep or not baud.isdigit():
            dev, baud = spec, ""
        cli.append({"kind": "serial", "device": dev, "baud": int(baud) if baud else 57600})
    for spec in a.tcp:
        host, _, port = spec.rpartition(":")
        cli.append({"kind": "tcp", "host": host or spec, "port": int(port) if port.isdigit() else 5760})
    conns = Connections(core, data)
    conns.setup(cli)
    safety = Safety(core)
    tasks = TaskEngine(core, safety)
    Photos(core, safety, tasks)
    behaviors = BehaviorEngine(core, safety)
    flight = Flight(core, behaviors)
    routes = Routes(core, safety, tasks, behaviors, flight)
    sim = SimManager(core)
    sim.connect(routes, flight, behaviors, tasks)
    await core.start()
    await tasks.start()
    behaviors.start_background()
    core._tasks.append(asyncio.create_task(conns.run()))

    stop = asyncio.Event()
    server = Server(core, safety, tasks, a.host, a.http_port, sim=sim, on_quit=stop.set,
                    conns=conns, behaviors=behaviors, flight=flight, routes=routes)
    try:
        await server.start()
    except OSError:
        print(f"Port {a.http_port} is busy: is swarmctl already running? Try --http-port 8081")
        return
    # only now that the port is ours: a second launch must not touch the running one's drones
    sweep = asyncio.create_task(sim.sweep())
    if a.sim:
        await sim.start("fast", a.sim, a.sim_groups, a.sim_speedup, a.sim_lat, a.sim_lon, a.sim_dual)
    url = f"http://{'127.0.0.1' if a.host == '0.0.0.0' else a.host}:{a.http_port}/"
    print(f"swarmctl {__version__} running at {url}  (data folder: {data})", flush=True)
    if not a.no_window:
        open_window(url, data, a.browser)
    await stop.wait()
    print("Shutting down…")
    await sweep
    for r in behaviors.active():
        await behaviors.stop(r.id, "swarmctl closing")
    await sim.stop()
    await core.stop()


def main(argv=None):
    a = parse_args(argv)
    logging.basicConfig(level=logging.DEBUG if a.verbose else logging.INFO, format="%(asctime)s %(message)s",
                        datefmt="%H:%M:%S")
    try:
        asyncio.run(amain(a))
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
