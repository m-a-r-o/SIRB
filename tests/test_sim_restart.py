"""Stopping the simulator and starting a new run (other size, other engine) must bring the new
drones in: stopped peers are forgotten, and nothing from the old run touches the new one."""
import asyncio
import tempfile

import pytest

from swarmctl.core import Core
from swarmctl.sim_manager import SimManager
from tests.test_e2e import free_port, wait_for


@pytest.mark.asyncio
async def test_fast_sim_restart_with_other_sizes():
    port = free_port()
    core = Core(tempfile.mkdtemp())
    core.add_udp(port, "127.0.0.1", name="WiFi")
    await core.start()
    sim = SimManager(core)
    try:
        for n, groups in ((24, 4), (5, 1), (6, 2), (24, 4)):
            await sim.start("fast", n, groups=groups, speedup=1)
            assert await wait_for(lambda: len([v for v in core.vehicles.values() if v.connected]) == n, 15), \
                (n, len(core.vehicles))
            if groups > 1:
                assert await wait_for(lambda: len(core.groups) == groups, 5), core.groups
            await sim.stop()
            assert not core.vehicles
            udp = core.links[0]
            await asyncio.sleep(1.5)                 # heartbeats keep going: none to the stopped peers
            assert not udp.remotes(), udp.remotes()
            await asyncio.sleep(1.0)
    finally:
        await sim.stop()
        await core.stop()
