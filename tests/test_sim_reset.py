"""Resetting the simulation, and simulated drones left running by a SIRB that was closed abruptly."""
import asyncio
import json
import os
import subprocess
import sys
import time
from pathlib import Path

import pytest

from swarmctl import sim_process
from swarmctl.behaviors import BehaviorEngine
from swarmctl.core import Core
from swarmctl.flight import Flight
from swarmctl.missions import load_plugins
from swarmctl.route import Routes
from swarmctl.safety import Safety
from swarmctl.server import Server
from swarmctl.sim_manager import SimManager
from swarmctl.simulator import FakeCopter
from swarmctl.tasks import TaskEngine
from tests.test_e2e import HOME, free_port, wait_for
from swarmctl.geo import offset_ll

FAKE = Path(__file__).parent / "fake_sitl.py"


class App:
    """The parts __main__ puts together, without a window."""

    def __init__(self, data, port):
        load_plugins()
        self.core = Core(data)
        self.core.add_udp(port, "127.0.0.1", name="WiFi")
        self.safety = Safety(self.core)
        self.tasks = TaskEngine(self.core, self.safety)
        self.behaviors = BehaviorEngine(self.core, self.safety)
        self.flight = Flight(self.core, self.behaviors)
        self.routes = Routes(self.core, self.safety, self.tasks, self.behaviors, self.flight)
        self.sim = SimManager(self.core)
        self.sim.connect(self.routes, self.flight, self.behaviors, self.tasks)
        self.server = Server(self.core, self.safety, self.tasks, sim=self.sim, behaviors=self.behaviors,
                             flight=self.flight, routes=self.routes)

    async def op(self, op, **kw):
        return await self.server.dispatch(dict(kw, op=op))

    def live(self):
        return sorted(s for s, v in self.core.vehicles.items() if v.connected)

    async def ready(self, ids):
        return await wait_for(lambda: self.live() == ids and
                              all(self.core.vehicles[s].home and not self.core.vehicles[s].launch_problem() for s in ids), 20)


def area():
    return [offset_ll(*HOME, n, e) for n, e in [(40, -60), (40, 60), (140, 60), (140, -60)]]


async def plan(app, ids):
    r = await app.op("plan", kind="split", mission_type="Grid survey", params={"altitude": 20, "speed": 8, "lane_spacing": 20},
                     area=area(), drones=ids)
    return app.tasks.layers[r["layer_id"]]


def spawn(base, n, port, parent="import subprocess,sys; print(subprocess.Popen(sys.argv[1:],stdout=subprocess.DEVNULL).pid)"):
    """An autopilot whose parent ends at once, as when SIRB is closed abruptly. Returns its process id."""
    wd = base / f"drone{n}"
    wd.mkdir(parents=True, exist_ok=True)
    out = subprocess.run([sys.executable, "-c", parent, sys.executable, str(FAKE), "--home", f"{HOME[0]},{HOME[1]},100,0",
                          "--defaults", f"copter.parm,{wd / 'swarm.parm'}", "--sysid", str(n),
                          "--serial0", f"udpclient:127.0.0.1:{port}"], cwd=wd, stdout=subprocess.PIPE, timeout=20)
    return int(out.stdout)


@pytest.mark.asyncio
async def test_reset_clears_a_flying_formation_and_its_plans(tmp_path):
    app = App(tmp_path, free_port())
    await app.core.start()
    await app.tasks.start()
    try:
        await app.op("sim_start", count=3, groups=2, speedup=3, dual=True)
        assert await app.ready([1, 2, 3])
        L = await plan(app, [1])
        assert L.info["simulated"]
        await app.op("takeoff", scope={"type": "fleet"}, alt=10)
        assert await wait_for(lambda: all(v.flight_state == "Flying" and v.alt > 9 for v in app.core.vehicles.values()), 30)
        r = await app.op("beh_start", kind="Formation (ground-driven)", leader=1, followers=[2, 3],
                         offsets={"2": (8, -8, 0), "3": (-8, -8, 0)})
        assert r["started"], r
        assert app.behaviors._load_saved()
        out = await app.op("sim_reset")
        assert out["removed"] == [1, 2, 3] and not out["running"]
        await asyncio.sleep(1.5)
        snap = app.server.snapshot()
        assert not snap["vehicles"] and not snap["groups"] and not snap["behaviors"] and not snap["moves"]
        assert not app.tasks.layers and json.loads((tmp_path / "plans.json").read_text()) == []
        assert [l["name"] for l in snap["links"]] == ["WiFi"]
        assert snap["links"][0]["level"] == "idle"      # not reported as a link that failed
        assert not app.behaviors._load_saved()          # never written to a real drone 1, 2 or 3
        await app.op("sim_start", count=2)
        assert await app.ready([1, 2])
        await app.op("sim_reset")
    finally:
        await app.sim.stop()
        await app.core.stop()


@pytest.mark.asyncio
async def test_stop_keeps_plans_but_they_need_writing_again(tmp_path):
    app = App(tmp_path, free_port())
    await app.core.start()
    try:
        await app.op("sim_start", count=2)
        assert await app.ready([1, 2])
        L = await plan(app, [1, 2])
        L.status = "uploaded"
        await app.op("sim_stop")
        assert not app.core.vehicles and app.tasks.layers[L.id].status == "saved"
    finally:
        await app.sim.stop()
        await app.core.stop()


@pytest.mark.asyncio
async def test_reset_leaves_other_drones_alone(tmp_path):
    port = free_port()
    app = App(tmp_path, port)
    await app.core.start()
    real = FakeCopter(1, HOME, [("127.0.0.1", port)])
    await real.links[0].open()

    async def fly():
        while True:
            real.stream(time.monotonic())
            await asyncio.sleep(0.05)
    job = asyncio.create_task(fly())
    try:
        assert await app.ready([1])
        L = await plan(app, [1])
        assert "simulated" not in L.info
        app.core.set_group([1], "Mine")
        await app.op("sim_start", count=2)
        assert await app.ready([1, 2, 3])
        out = await app.op("sim_reset")
        assert out["removed"] == [2, 3] and app.live() == [1]
        assert out["outside"] == [1]                    # says that another program is sending it
        assert app.core.groups == {"Mine": [1]} and L.id in app.tasks.layers
        # heard over a radio or the network, it is not even mentioned
        r = app.core.routes[1]
        r["SiK"] = (app.core.links[0], "COM5", time.monotonic())
        assert (await app.op("sim_reset"))["outside"] == []
        # a simulator elsewhere on this computer that was closed: the dead drone goes too
        del r["SiK"]
        job.cancel()
        assert await wait_for(lambda: app.live() == [], 6)
        assert (await app.op("sim_reset"))["removed"] == [1] and not app.core.vehicles
    finally:
        job.cancel()
        await app.sim.stop()
        await app.core.stop()


@pytest.mark.asyncio
@pytest.mark.parametrize("how", ["launch", "start", "reset"])
async def test_autopilots_left_running_are_ended(tmp_path, how):
    port = free_port()
    pids = [spawn(tmp_path.resolve() / "sitl", n, port) for n in (1, 2, 3)]
    app = App(tmp_path, port)
    await app.core.start()
    try:
        assert await wait_for(lambda: app.live() == [1, 2, 3], 15)
        assert set(sim_process.find_leftovers(app.core.data_dir / "sitl")) >= set(pids)
        if how == "launch":
            await app.sim.sweep()
        elif how == "start":
            await app.op("sim_start", count=2)
            assert app.sim.sysids == [1, 2]             # not numbered after the leftovers
            assert await app.ready([1, 2])
            await app.op("sim_stop")
        else:
            await app.op("sim_reset")
            assert not list((tmp_path / "sitl").glob("*/eeprom.bin"))
        assert not sim_process.find_leftovers(app.core.data_dir / "sitl")
        await asyncio.sleep(1.5)
        assert not app.core.vehicles
    finally:
        await app.sim.stop()
        await app.core.stop()
        sim_process.end_leftovers(tmp_path.resolve() / "sitl")


@pytest.mark.asyncio
async def test_every_sitl_start_has_blank_memory(tmp_path):
    app = App(tmp_path, free_port())
    old = tmp_path / "sitl" / "drone1" / "eeprom.bin"
    old.parent.mkdir(parents=True)
    old.write_bytes(b"fence from an earlier run")
    launched = []
    with pytest.MonkeyPatch.context() as mp:
        def popen(*a, **kw):
            launched.append(old.exists())
            raise OSError("not really starting")
        mp.setattr(subprocess, "Popen", popen)
        with pytest.raises(OSError):
            app.sim._spawn_sitl(FAKE, 1, 1, 1, *HOME, 14550)
    assert launched == [False]


def test_only_our_own_abandoned_autopilots_match():
    base = Path("/home/me/swarmctl/sitl")
    cmd = lambda d, n: f"arducopter --defaults copter.parm,{d}{os.sep}drone{n}{os.sep}swarm.parm --sysid {n}"
    procs = {10: (1, cmd(base, 1)),                                  # abandoned
             11: (10, cmd(base, 2)),                                 # abandoned, restarted itself
             20: (1, "python -m swarmctl"), 21: (20, cmd(base, 3)),  # belongs to a SIRB that is running
             22: (21, cmd(base, 4)),
             30: (1, cmd("/home/me/other/sitl", 5)),                 # another data folder
             31: (1, "arducopter --sysid 6")}                        # someone else's simulator
    assert sim_process.find_leftovers(base, procs) == {10: 1, 11: 2}


@pytest.mark.skipif(os.name != "nt", reason="Windows job objects")
def test_windows_ends_autopilots_with_sirb(tmp_path):
    code = ("import subprocess,sys,os\nfrom swarmctl.sim_process import KillWithUs\nj=KillWithUs()\n"
            "p=subprocess.Popen(sys.argv[1:],stdout=subprocess.DEVNULL)\nassert j.add(p)\nprint(p.pid,flush=True)\nos._exit(1)")
    spawn(tmp_path.resolve() / "sitl", 1, free_port(), parent=code)
    time.sleep(1)
    assert not sim_process.find_leftovers(tmp_path.resolve() / "sitl")
