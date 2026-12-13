"""Connections the operator sets up in the UI: SiK radios (serial ports),
WiFi bridges (UDP listen, or TCP to a DroneBridge) and anything else that
speaks MAVLink. Saved to connections.json and reopened on every start."""
from __future__ import annotations

import json
from pathlib import Path

DEFAULT = [{"kind": "udp", "port": 14550}]
BAUDS = [57600, 115200, 230400, 460800, 921600]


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

    def status(self) -> dict:
        saved = {link_name(s) for s in self.specs}
        links = []
        for l in self.core.links:
            info = l.info()
            info["saved"] = l.name in saved
            info["drones"] = sorted(s for s, v in self.core.vehicles.items()
                                    if l.name in v.links and v.connected)
            links.append(info)
        return {"links": links, "ports": list_ports(), "bauds": BAUDS}
