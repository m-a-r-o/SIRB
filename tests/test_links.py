"""Link health: packet rate, recent loss, SiK radio signal and the level shown in the health strip."""
import asyncio

import pytest

from tests.test_launch import setup
from tests.test_e2e import wait_for


@pytest.mark.asyncio
async def test_link_health_rate_loss_and_radio():
    core, tasks, copters, sim = await setup(3, speedup=1)
    try:
        await asyncio.sleep(3)
        (h,) = core.link_health()
        assert h["drones"] == [1, 2, 3] and h["pps"] > 10, h
        assert h["level"] == "ok", h
        assert h["radio"] and h["radio"]["margin"] > 30 and -60 < h["radio"]["rssi"] < -30, h
        v = core.vehicles[2].to_dict()
        assert "radio" in v["links"]["WiFi"], v["links"]

        # drone 2's link starts losing a third of its packets: the strip warns within seconds
        copters[1].links[0].drop = 0.35
        assert await wait_for(lambda: core.link_health()[0]["level"] == "bad", 8), core.link_health()
        h = core.link_health()[0]
        assert "packets lost" in h["why"] and h["loss"] >= 20, h

        # and recovers: the loss shown is recent, not since start-up
        copters[1].links[0].drop = 0.0
        assert await wait_for(lambda: core.link_health()[0]["level"] == "ok", 15), core.link_health()
        assert core.vehicles[2].links["WiFi"].loss_pct() > 1        # the all-time figure still remembers
    finally:
        sim.cancel()
        await core.stop()
