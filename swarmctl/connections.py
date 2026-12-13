"""Connections the operator sets up in the UI: SiK radios (serial ports),
WiFi bridges (UDP listen, or TCP to a DroneBridge) and anything else that
speaks MAVLink. Saved to connections.json and reopened on every start."""
from __future__ import annotations

import asyncio
import ipaddress
import json
import os
import socket
import time
from pathlib import Path

DEFAULT = [{"kind": "udp", "port": 14550}]
BAUDS = [57600, 115200, 230400, 460800, 921600]
SETTINGS_DEFAULT = {"auto_radios": True, "wifi_discovery": True}
PROBE_BAUDS = [57600, 115200]          # SiK radios, then a flight controller on USB
PROBE_SECONDS = 2.5                    # a drone sends a heartbeat every second


def probe(device: str, bauds: list[int], seconds: float = PROBE_SECONDS) -> dict:
    """Open a serial port and listen for a drone. Runs in a thread; only reads, never writes.
    Returns {"device", "baud", "sysid", "sik", "error"}: sysid is None if no drone was heard."""
    os.environ.setdefault("MAVLINK20", "1")
    from pymavlink.dialects.v20 import ardupilotmega as mavlink
    import serial
    out = {"device": device, "baud": None, "sysid": None, "sik": False, "error": ""}
    for baud in bauds:
        try:
            port = serial.Serial(device, baud, timeout=0.2)
        except Exception as e:
            msg = str(e)
            low = msg.lower()
            out["error"] = ("in use by another program (close Mission Planner or QGroundControl)"
                            if any(k in low for k in ("access is denied", "permission", "busy", "in use", "errno 16"))
                            else msg)
            return out
        parser = mavlink.MAVLink(None)
        parser.robust_parsing = True
        try:
            end = time.monotonic() + seconds
            while time.monotonic() < end:
                data = port.read(1024)
                for m in parser.parse_buffer(data) or [] if data else []:
                    t = m.get_type()
                    if t == "RADIO_STATUS" and m.get_srcSystem() == 51:
                        out["sik"] = True
                    elif t == "HEARTBEAT" and m.get_srcComponent() == 1 and m.autopilot != mavlink.MAV_AUTOPILOT_INVALID \
                            and m.type != mavlink.MAV_TYPE_GCS:
                        out.update(baud=baud, sysid=m.get_srcSystem())
                        return out
        finally:
            port.close()
    return out


def local_ips() -> set[str]:
    """This computer's IPv4 addresses."""
    ips = set()
    try:
        for info in socket.getaddrinfo(socket.gethostname(), None, socket.AF_INET):
            ips.add(info[4][0])
    except OSError:
        pass
    try:                                   # the address used for the default route (no packet is sent)
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
            s.connect(("10.255.255.255", 1))
            ips.add(s.getsockname()[0])
    except OSError:
        pass
    return ips


def broadcast_addresses() -> list[str]:
    """Where a broadcast reaches every Wi-Fi bridge on this computer's networks: the subnet broadcast of each
    local IPv4 address (assuming the usual /24) plus 255.255.255.255."""
    ips = local_ips()
    out = set()
    for ip in ips:
        a = ipaddress.ip_address(ip)
        if a.is_loopback or a.is_link_local:
            continue
        out.add(str(ipaddress.ip_network(f"{ip}/24", strict=False).broadcast_address))
    return sorted(out) + ["255.255.255.255"]


def link_name(spec: dict) -> str:
    k = spec["kind"]
    if k == "serial":
        return f"SiK {Path(spec['device']).name}"
    if k == "udp":
        return "WiFi" if int(spec["port"]) == 14550 else f"UDP {spec['port']}"
    return f"TCP {spec['host']}:{spec['port']}"


def list_ports() -> list[dict]:
    """Serial ports on this computer, with a hint for ones that look like a telemetry radio."""
    try:
        from serial.tools import list_ports as lp
    except Exception:
        return []
    out = []
    for p in sorted(lp.comports(), key=lambda p: p.device):
        desc = " ".join(x for x in (p.description, p.manufacturer or "") if x and x != "n/a")
        radio = any(k in desc.lower() for k in ("ftdi", "ft231", "ft230", "cp210", "silicon labs", "usb serial", "sik",
                                                "3dr", "holybro", "rfd"))
        autopilot = any(k in desc.lower() for k in ("ardupilot", "pixhawk", "cube", "px4", "stm32", "chibios", "matek"))
        out.append({"device": p.device, "description": desc or p.device, "radio": radio, "autopilot": autopilot})
    return out


class Connections:
    def __init__(self, core, data_dir: Path):
        self.core = core
        self.path = Path(data_dir) / "connections.json"
        try:
            self.specs: list[dict] = json.loads(self.path.read_text())
        except Exception:
            self.specs = list(DEFAULT)
        self.session: list[dict] = []          # from the command line: used now, not saved
        self.settings_path = Path(data_dir) / "connection_settings.json"
        try:
            self.settings = {**SETTINGS_DEFAULT, **json.loads(self.settings_path.read_text())}
        except Exception:
            self.settings = dict(SETTINGS_DEFAULT)
        self.scan_result: dict[str, dict] = {}   # device -> last probe
        self.scanning = False
        self._known_ports: set[str] | None = None
        self.last_announce = 0.0

    def _save(self):
        self.path.write_text(json.dumps(self.specs, indent=1))

    def _make(self, spec: dict):
        name = link_name(spec)
        k = spec["kind"]
        if k == "serial":
            return self.core.add_serial(spec["device"], int(spec.get("baud") or 57600), name=name)
        if k == "udp":
            targets = [tuple(t) for t in spec.get("targets", [])]
            return self.core.add_udp(int(spec["port"]), name=name, targets=targets)
        if k == "tcp":
            return self.core.add_tcp(spec["host"], int(spec.get("port") or 5760), name=name)
        raise ValueError(f"Unknown connection type {k}")

    def setup(self, cli_specs: list[dict]):
        """Create the links before core.start() opens them."""
        self.session = cli_specs
        seen = set()
        for spec in self.specs + cli_specs:
            n = link_name(spec)
            if n not in seen:
                seen.add(n)
                self._make(spec)

    @staticmethod
    def normalise(spec: dict) -> dict:
        k = spec.get("kind")
        if k == "serial":
            if not spec.get("device"):
                raise ValueError("Pick a serial port")
            return {"kind": "serial", "device": str(spec["device"]), "baud": int(spec.get("baud") or 57600)}
        if k == "udp":
            port = int(spec.get("port") or 14550)
            if not 1 <= port <= 65535:
                raise ValueError("Port must be 1–65535")
            out = {"kind": "udp", "port": port}
            if spec.get("target"):
                host, _, tp = str(spec["target"]).rpartition(":")
                out["targets"] = [[host or spec["target"], int(tp) if tp.isdigit() else 14555]]
            return out
        if k == "tcp":
            if not spec.get("host"):
                raise ValueError("Enter the bridge's IP address")
            return {"kind": "tcp", "host": str(spec["host"]).strip(), "port": int(spec.get("port") or 5760)}
        raise ValueError("Unknown connection type")

    async def add(self, spec: dict, save: bool = True) -> dict:
        spec = self.normalise(spec)
        name = link_name(spec)
        if any(l.name == name for l in self.core.links):
            raise ValueError(f"{name} is already connected")
        link = self._make(spec)
        try:
            await self.core.open_link(link)
        except OSError as e:
            raise ValueError(f"Could not open {name}: {e}")
        if save:
            self.specs = [s for s in self.specs if link_name(s) != name] + [spec]
            self._save()
        return {"name": name}

    def remove(self, name: str) -> dict:
        self.core.remove_link(name)
        self.specs = [s for s in self.specs if link_name(s) != name]
        self._save()
        return {}

    # ------------------------------------------------------------------ discovery
    def set_settings(self, **kw) -> dict:
        for k in SETTINGS_DEFAULT:
            if k in kw:
                self.settings[k] = bool(kw[k])
        self.settings_path.write_text(json.dumps(self.settings))
        return self.settings

    def _open_devices(self) -> set[str]:
        return {getattr(l, "device", None) for l in self.core.links if l.kind == "serial"}

    async def scan(self, all_ports: bool = True, devices: list[str] | None = None) -> dict:
        """Listen on each serial port that is not already connected, in parallel, to find which drone
        (if any) is behind it. Radio-looking ports only unless all_ports."""
        if self.scanning:
            raise ValueError("A scan is already running")
        self.scanning = True
        try:
            ports = list_ports()
            busy = self._open_devices()
            todo = [p for p in ports if p["device"] not in busy and (devices is None or p["device"] in devices)
                    and (all_ports or p["radio"] or devices is not None)]
            for p in todo:
                self.scan_result[p["device"]] = {"device": p["device"], "probing": True}
            saved = {s["device"]: s.get("baud") for s in self.specs if s["kind"] == "serial"}

            async def one(p):
                bauds = PROBE_BAUDS[:]
                if saved.get(p["device"]) and saved[p["device"]] not in bauds:
                    bauds.insert(0, saved[p["device"]])
                if p["autopilot"]:
                    bauds = [115200] + [b for b in bauds if b != 115200]
                r = await asyncio.to_thread(probe, p["device"], bauds)
                r["t"] = time.time()
                self.scan_result[p["device"]] = r
            await asyncio.gather(*(one(p) for p in todo))
            return self.status()
        finally:
            self.scanning = False

    async def connect_all(self, devices: list[str] | None = None) -> dict:
        """One click: find every drone behind a serial port and connect them, lowest system ID first.
        Wi-Fi bridges need nothing here: they are found by the broadcast on the Wi-Fi link."""
        await self.scan(all_ports=True, devices=devices)
        found = sorted((r for r in self.scan_result.values() if r.get("sysid") is not None and
                        r["device"] not in self._open_devices() and (devices is None or r["device"] in devices)),
                       key=lambda r: r["sysid"])
        done, failed = [], {}
        for r in found:
            try:
                await self.add({"kind": "serial", "device": r["device"], "baud": r["baud"]})
                done.append({"device": r["device"], "sysid": r["sysid"]})
            except ValueError as e:
                failed[r["device"]] = str(e)
        self.announce()
        if done:
            self.core.event("info", "Connected " + ", ".join(f"{os.path.basename(d['device'])} (drone {d['sysid']})" for d in done))
        return {"connected": done, "failed": failed, **self.status()}

    def wifi_link(self):
        return next((l for l in self.core.links if l.kind == "udp" and getattr(l, "transport", None)), None)

    def announce(self, extra: list[str] | None = None, port: int = 14550) -> int:
        """Send one GCS heartbeat to the broadcast address(es) from the Wi-Fi link's own port. Every
        DroneBridge ESP32 in Wi-Fi client mode that hears it adds this computer as a receiver and starts
        sending its drone's telemetry here: no per-bridge setup."""
        l = self.wifi_link()
        if not l:
            return 0
        sock = l.transport.get_extra_info("socket")
        try:
            sock.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
        except OSError:
            pass
        os.environ.setdefault("MAVLINK20", "1")
        from pymavlink.dialects.v20 import ardupilotmega as mavlink
        # our own broadcast comes back to this socket: the link must not mistake it for a bridge
        l.ignore_self = {(ip, l.port) for ip in local_ips() | {"127.0.0.1"}}
        hb = l.pack(mavlink.MAVLink_heartbeat_message(mavlink.MAV_TYPE_GCS, mavlink.MAV_AUTOPILOT_INVALID, 0, 0, 0, 3))
        n = 0
        for addr in (extra or broadcast_addresses()):
            try:
                l.transport.sendto(hb, (addr, port))
                n += 1
            except OSError:
                pass
        self.last_announce = time.time()
        return n

    async def add_bridge(self, ip: str) -> dict:
        """A bridge on a network the broadcast does not reach: send it a heartbeat directly and keep it as a
        fixed target, so it is told about this computer on every start."""
        ip = ip.strip()
        ipaddress.ip_address(ip)
        l = self.wifi_link()
        if not l:
            raise ValueError("No Wi-Fi (UDP) connection is open")
        if (ip, 14550) not in l.targets:
            l.targets.append((ip, 14550))
        for s_ in self.specs:
            if s_["kind"] == "udp" and int(s_["port"]) == getattr(l, "port", None):
                t = s_.setdefault("targets", [])
                if [ip, 14550] not in t:
                    t.append([ip, 14550])
        self._save()
        self.announce([ip])
        return self.status()

    async def run(self):
        """Background: plug-and-play radios, and the Wi-Fi announce every few seconds."""
        while True:
            try:
                if self.settings["wifi_discovery"] and time.time() - self.last_announce > 3:
                    self.announce()
                if self.settings["auto_radios"] and not self.scanning:
                    # only ports that look like a telemetry radio or a flight controller: opening some other
                    # USB serial device (an Arduino, say) can reset it
                    now = {p["device"] for p in list_ports() if p["radio"] or p["autopilot"]}
                    new = sorted(now - (self._known_ports or set()) - self._open_devices())
                    self._known_ports = now
                    if new:
                        await self.connect_all(devices=new)
            except Exception as e:     # never let discovery take the program down
                self.core.event("warn", f"Connection discovery: {e}")
            await asyncio.sleep(1.5)

    def status(self) -> dict:
        saved = {link_name(s) for s in self.specs}
        links = []
        for l in self.core.links:
            info = l.info()
            info["saved"] = l.name in saved
            info["drones"] = sorted(s for s, v in self.core.vehicles.items()
                                    if l.name in v.links and v.connected)
            links.append(info)
        open_dev = {getattr(l, "device", None): l.name for l in self.core.links if l.kind == "serial"}
        ports = []
        for p in list_ports():
            r = self.scan_result.get(p["device"], {})
            name = open_dev.get(p["device"])
            drones = next((x["drones"] for x in links if x["name"] == name), []) if name else []
            ports.append({**p, "link": name, "drones": drones, "probing": bool(r.get("probing")),
                          "found": r.get("sysid"), "baud": r.get("baud"), "error": r.get("error", ""),
                          "scanned": "t" in r})
        bridges = []
        now = time.monotonic()
        for l in self.core.links:
            if l.kind != "udp":
                continue
            for addr, t in getattr(l, "heard", {}).items():
                if now - t > 60:
                    continue
                ds = sorted(s for s, routes in self.core.routes.items()
                            if routes.get(l.name) and routes[l.name][1] == addr and s in self.core.vehicles)
                st = [self.core.vehicles[s].links.get(l.name) for s in ds]
                radio = next((x.radio for x in st if x and x.radio), None)
                bridges.append({"link": l.name, "addr": f"{addr[0]}:{addr[1]}", "drones": ds, "age": round(now - t, 1),
                                "rssi": radio.get("rssi") if radio else None})
        bridges.sort(key=lambda b: (b["drones"] or [999])[0])
        return {"links": links, "ports": ports, "bauds": BAUDS, "bridges": bridges, "settings": self.settings,
                "scanning": self.scanning, "broadcast": broadcast_addresses(), "announced": self.last_announce}
