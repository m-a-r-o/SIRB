"""Scale check: 100 simulated drones against one core.

    python tools/scale_test.py --count 100

Reports discovery time, how long a fleet-wide Pause takes to be confirmed by
every drone, how long a plan for all of them takes, and the snapshot cost."""
import argparse
import asyncio
import json
import tempfile
import time

from swarmctl.core import Core
from swarmctl.geo import offset_ll
from swarmctl.missions import load_plugins
from swarmctl.safety import Safety
from swarmctl.server import Server
from swarmctl.simulator import run as run_sim
from swarmctl.tasks import TaskEngine
from swarmctl.vehicle import GUIDED, LOITER

HOME = (-35.3632, 149.1652)


async def main(n, port):
    load_plugins()
    core = Core(tempfile.mkdtemp())
    core.add_udp(port, "127.0.0.1")
    safety = Safety(core)
    tasks = TaskEngine(core, safety)
    await core.start()
    t0 = time.monotonic()
    sim = asyncio.create_task(run_sim(n, [("127.0.0.1", port)], *HOME, speedup=4))
    while not (len(core.vehicles) == n and all(v.home for v in core.vehicles.values())):
        await asyncio.sleep(0.1)
    print(f"discovered {n} drones (with home position) in {time.monotonic() - t0:.1f} s")

    t0 = time.monotonic()
    async def up(s):
        await core.set_mode(s, GUIDED)
        await core.arm(s)
        await core.takeoff(s, 20)
    await asyncio.gather(*(up(s) for s in core.vehicles))
    while sum(v.alt > 5 for v in core.vehicles.values()) < n:
        await asyncio.sleep(0.2)
    print(f"{n} drones armed and airborne in {time.monotonic() - t0:.1f} s")

    t0 = time.monotonic()
    r = await safety.pause({"type": "fleet"})
    ok = sum(r["holding"].values())
    print(f"PAUSE: {ok}/{n} confirmed in LOITER (by heartbeat) in {time.monotonic() - t0:.2f} s")
    bad = {s: v.mode_name for s, v in core.vehicles.items() if v.mode != LOITER}
    if bad:
        print("not holding:", bad)

    area = [offset_ll(*HOME, a, b) for a, b in [(100, -300), (100, 400), (-400, 450), (-450, -350)]]
    t0 = time.monotonic()
    L = tasks.plan(kind="split", mission_type="Grid survey", params={"altitude": 40, "lane_spacing": 5},
                   area=area, nofly=[], drones=list(core.vehicles), replace=True)
    print(f"planned {len(L.missions)} drones, {sum(s['lanes'] for s in L.stats.values())} lanes in {time.monotonic() - t0:.2f} s"
          f"; {len(L.warnings)} separation warnings")

    srv = Server(core, safety, tasks)
    t0 = time.monotonic()
    for _ in range(20):
        snap = json.dumps(srv.snapshot())
    print(f"snapshot: {len(snap) / 1024:.0f} KB, {1000 * (time.monotonic() - t0) / 20:.1f} ms each")
    rx = sum(l.rx_packets for l in core.links)
    t0 = time.monotonic()
    await asyncio.sleep(5)
    rate = (sum(l.rx_packets for l in core.links) - rx) / (time.monotonic() - t0)
    print(f"telemetry in: {rate:.0f} messages/s")
    sim.cancel()
    await core.stop()


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--count", type=int, default=100)
    ap.add_argument("--port", type=int, default=14570)
    a = ap.parse_args()
    asyncio.run(main(a.count, a.port))
