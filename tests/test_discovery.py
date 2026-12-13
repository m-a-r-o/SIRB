"""Finding drones behind serial ports (a pseudo-terminal stands in for a USB SiK radio) and the
Wi-Fi broadcast that registers this computer with DroneBridge bridges."""
import asyncio
import os
import socket
import sys
import tempfile
import threading
import time

import pytest

os.environ.setdefault("MAVLINK20", "1")
from pymavlink.dialects.v20 import ardupilotmega as mavlink  # noqa: E402

from swarmctl import connections as C  # noqa: E402
from swarmctl.core import Core  # noqa: E402
from tests.test_e2e import free_port, wait_for  # noqa: E402

pytestmark = pytest.mark.skipif(sys.platform == "win32", reason="needs a POSIX pseudo-terminal")


class FakeRadio:
    """The drone side of a radio link: writes a heartbeat (and SiK RADIO_STATUS) every 0.3 s."""

    def __init__(self, sysid):
        import pty
        self.master, slave = pty.openpty()
        import tty
        tty.setraw(slave)
        self.device = os.ttyname(slave)
        self.slave = slave
        self.stop = False
        self.mav = mavlink.MAVLink(None, srcSystem=sysid, srcComponent=1)
        self.radio = mavlink.MAVLink(None, srcSystem=51, srcComponent=68)
        threading.Thread(target=self.run, daemon=True).start()

    def run(self):
        while not self.stop:
            hb = mavlink.MAVLink_heartbeat_message(mavlink.MAV_TYPE_QUADROTOR, mavlink.MAV_AUTOPILOT_ARDUPILOTMEGA,
                                                   0, 5, mavlink.MAV_STATE_STANDBY, 3)
            rs = mavlink.MAVLink_radio_status_message(180, 175, 90, 40, 42, 0, 0)
            try:
                os.write(self.master, hb.pack(self.mav) + rs.pack(self.radio))
                self.mav.seq = (self.mav.seq + 1) % 256
                self.radio.seq = (self.radio.seq + 1) % 256
            except OSError:
                return
            time.sleep(0.3)


def test_probe_finds_the_drone_behind_a_port():
    r = FakeRadio(7)
    try:
        out = C.probe(r.device, [57600], seconds=2)
        assert out["sysid"] == 7 and out["baud"] == 57600 and not out["error"], out
    finally:
        r.stop = True


@pytest.mark.asyncio
async def test_connect_all_in_order_and_radio_signal(monkeypatch):
    radios = [FakeRadio(s) for s in (3, 1, 2)]
    monkeypatch.setattr(C, "list_ports", lambda: [{"device": r.device, "description": "FT231X USB UART", "radio": True,
                                                   "autopilot": False} for r in radios])
    core = Core(tempfile.mkdtemp())
    conns = C.Connections(core, core.data_dir)
    conns.specs = []
    await core.start()
    try:
        res = await conns.connect_all()
        assert [d["sysid"] for d in res["connected"]] == [1, 2, 3]          # lowest system ID first
        assert await wait_for(lambda: set(core.vehicles) == {1, 2, 3}, 5)
        st = conns.status()
        assert all(p["link"] and p["drones"] for p in st["ports"]), st["ports"]
        assert await wait_for(lambda: all(x["radio"] for x in core.link_health()), 10), \
            [(x["name"], x["rx"], x["drones"], x["radio"]) for x in core.link_health()]
        h = core.link_health()
        assert all(x["radio"]["src"] == "sik" for x in h), h
        assert all(x["radio"]["margin"] > 50 for x in h), h                 # (180-40)/1.9 dB
        # a second Connect all finds nothing new and does not open anything twice
        res = await conns.connect_all()
        assert res["connected"] == [] and len(core.links) == 3
    finally:
        for r in radios:
            r.stop = True
        await core.stop()


@pytest.mark.asyncio
async def test_plugging_in_a_radio_connects_it(monkeypatch):
    radios = []
    monkeypatch.setattr(C, "list_ports", lambda: [{"device": r.device, "description": "CP2102", "radio": True,
                                                   "autopilot": False} for r in radios])
    core = Core(tempfile.mkdtemp())
    conns = C.Connections(core, core.data_dir)
    conns.specs = []
    conns.settings["wifi_discovery"] = False
    await core.start()
    task = asyncio.create_task(conns.run())
    try:
        await asyncio.sleep(2)
        radios.append(FakeRadio(4))           # plugged in while running
        assert await wait_for(lambda: 4 in core.vehicles and core.vehicles[4].connected, 10)
    finally:
        task.cancel()
        for r in radios:
            r.stop = True
        await core.stop()


@pytest.mark.asyncio
async def test_wifi_announce_reaches_a_bridge():
    """A stand-in bridge listening on a port gets the GCS heartbeat sent from the Wi-Fi link's own port,
    which is how a real DroneBridge learns where to send telemetry."""
    gcs_port, bridge_port = free_port(), free_port()
    core = Core(tempfile.mkdtemp())
    core.add_udp(gcs_port, "127.0.0.1", name="WiFi")
    conns = C.Connections(core, core.data_dir)
    await core.start()
    bridge = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    bridge.bind(("127.0.0.1", bridge_port))
    bridge.settimeout(2)
    try:
        assert conns.announce(["127.0.0.1"], port=bridge_port) == 1
        data, addr = await asyncio.to_thread(bridge.recvfrom, 1024)
        assert addr[1] == gcs_port                 # sent from the Wi-Fi link's port, so replies come back to it
        p = mavlink.MAVLink(None)
        (m,) = p.parse_buffer(data)
        assert m.get_type() == "HEARTBEAT" and m.type == mavlink.MAV_TYPE_GCS
        assert C.broadcast_addresses()[-1] == "255.255.255.255"
    finally:
        bridge.close()
        await core.stop()
