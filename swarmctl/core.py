"""The core engine: owns links, the vehicle state store, and the MAVLink
command/mission protocols. Runs headless; the UI and scripts talk to it."""
from __future__ import annotations

import asyncio
import json
import logging
import math
import time
from collections import deque
from pathlib import Path

from .commands import label as command_label
from .links import Link, SerialLink, TcpLink, UdpLink, mavlink
from .vehicle import MODES, LinkStat, Vehicle, estimate_cells

log = logging.getLogger("swarmctl")

# Telemetry each drone is asked for (message id -> Hz). Enough for a swarm,
# small enough for a SiK radio (about 1 KB/s per drone).
STREAMS = {33: 4.0, 1: 1.0, 24: 1.0, 74: 2.0, 42: 1.0, 245: 2.0}
# Chatty messages that ArduPilot streams by default and the swarm doesn't need.
QUIET = [27, 29, 36, 65, 116, 62, 129, 137, 152, 163, 178, 193, 241]

ACK_IN_PROGRESS = 5
MISSION_ERRORS = {1: "generic error", 2: "it does not support this altitude frame", 3: "it does not support this command",
                  4: "no space left for this many items", 5: "a value is not valid", 6: "parameter 1 is not valid",
                  7: "parameter 2 is not valid", 8: "parameter 3 is not valid", 9: "parameter 4 is not valid",
                  10: "x or latitude is not valid", 11: "y or longitude is not valid", 12: "z or height is not valid",
                  13: "items arrived out of order", 14: "it is not accepting missions now", 15: "cancelled"}


def valid_position(lat, lon):
    return (lat != 0 or lon != 0) and abs(lat) <= 900000000 and abs(lon) <= 1800000000


class CommandError(Exception):
    pass


class Core:
    def __init__(self, data_dir: str | Path = "swarmctl_data"):
        self.links: list[Link] = []
        self.vehicles: dict[int, Vehicle] = {}
        self.routes: dict[int, dict[str, tuple[Link, object, float]]] = {}
        self.events: deque = deque(maxlen=300)
        self._event_id = 0
        self._ack_waiters: dict[tuple[int, int], list[asyncio.Future]] = {}
        self._param_waiters: dict[tuple[int, str], list[asyncio.Future]] = {}
        self._mission_queues: dict[int, asyncio.Queue] = {}
        self._mission_locks: dict[int, asyncio.Lock] = {}
        self._last_pos_ms: dict[int, int] = {}
        self.listeners: list = []           # callables(vehicle, msg) e.g. safety/task engine
        self.mode_listeners: list = []      # callables(vehicle, old, new, external)
        self.relays: dict[int, set[int]] = {}   # leader sysid -> drones that get its position packets
        self.data_dir = Path(data_dir).expanduser().resolve()
        self.data_dir.mkdir(parents=True, exist_ok=True)
        self.registry = self._load_json("fleet.json", {})
        self.groups: dict[str, list[int]] = self.registry.pop("_groups", {}) if isinstance(self.registry, dict) else {}
        self._tasks: list[asyncio.Task] = []
        self.fanout = asyncio.Semaphore(16)   # limit concurrent multi-drone operations
        self.started = time.monotonic()

    # ------------------------------------------------------------------ setup
    def add_udp(self, port: int, host: str = "0.0.0.0", name: str | None = None, targets=None) -> Link:
        l = UdpLink(name or f"udp:{port}", self._on_message, port, host, targets)
        self.links.append(l)
        return l

    def add_serial(self, device: str, baud: int = 57600, name: str | None = None) -> Link:
        l = SerialLink(name or f"serial:{device}", self._on_message, device, baud)
        self.links.append(l)
        return l

    def add_tcp(self, host: str, port: int = 5760, name: str | None = None) -> Link:
        l = TcpLink(name or f"TCP {host}:{port}", self._on_message, host, port)
        self.links.append(l)
        return l

    async def open_link(self, l: Link) -> Link:
        """Open a link added while running."""
        if l not in self.links:
            self.links.append(l)
        try:
            await l.open()
            self.event("info", f"Link {l.name} open")
        except Exception as e:
            l.error = str(e)
            self.links.remove(l)
            self.event("error", f"Link {l.name} failed: {e}")
            raise
        return l

    def remove_link(self, name: str) -> bool:
        for l in list(self.links):
            if l.name == name:
                l.close()
                self.links.remove(l)
                for r in self.routes.values():
                    r.pop(name, None)
                for v in self.vehicles.values():
                    v.links.pop(name, None)
                self.event("info", f"Link {name} closed")
                return True
        return False

    async def start(self):
        for l in self.links:
            try:
                await l.open()
                self.event("info", f"Link {l.name} open")
            except Exception as e:  # keep going with the links that work
                l.error = str(e)
                busy = isinstance(e, OSError) and e.errno in (98, 48, 10048)   # address in use (Linux/macOS/Windows)
                self.event("error", f"Link {l.name} failed: " + (
                    f"port {getattr(l, 'port', '')} is used by another program (Mission Planner or QGroundControl "
                    "still open?). Close it, then reconnect in Connections." if busy else str(e)))
        self._tasks.append(asyncio.create_task(self._gcs_heartbeat()))

    async def stop(self):
        for t in self._tasks:
            t.cancel()
        for l in self.links:
            l.close()

    # ------------------------------------------------------------------ events
    def event(self, level: str, text: str, sysid: int | None = None):
        self._event_id += 1
        self.events.append({"id": self._event_id, "t": time.time(), "level": level, "text": text, "sysid": sysid})
        getattr(log, "warning" if level in ("warn", "error") else "info")(("[%s] " % sysid if sysid else "") + text)

    # ------------------------------------------------------------------ registry
    def _load_json(self, name, default):
        p = self.data_dir / name
        try:
            return json.loads(p.read_text())
        except Exception:
            return default

    def save_registry(self):
        reg = {str(v.sysid): {"name": v.name, "group": v.group, "profile": v.profile} for v in self.vehicles.values()}
        for k, val in self.registry.items():
            reg.setdefault(k, val)
        reg["_groups"] = self.groups
        (self.data_dir / "fleet.json").write_text(json.dumps(reg, indent=1))

    def set_group(self, sysids: list[int], group: str):
        for g in self.groups.values():
            for s in sysids:
                if s in g:
                    g.remove(s)
        if group:
            self.groups.setdefault(group, [])
            self.groups[group] += [s for s in sysids if s not in self.groups[group]]
        for s in sysids:
            if s in self.vehicles:
                self.vehicles[s].group = group
        self.groups = {k: v for k, v in self.groups.items() if v}
        self.save_registry()

    def forget(self, sysids: list[int]):
        """Drop drones from the state store (e.g. when a simulation stops)."""
        gone = set(sysids)
        # the peers those drones were heard from, unless another (remaining) drone uses them too
        peers = {(l, rem) for s in gone for (l, rem, _) in self.routes.get(s, {}).values()}
        shared = {(l, rem) for s, r in self.routes.items() if s not in gone for (l, rem, _) in r.values()}
        for l, rem in peers - shared:
            if hasattr(l, "forget_peers"):
                l.forget_peers([rem])
        for s in gone:
            self.vehicles.pop(s, None)
            self.routes.pop(s, None)
            self._last_pos_ms.pop(s, None)
            self.registry.pop(str(s), None)
        used = {name for r in self.routes.values() for name in r}
        for l, _ in peers:
            if l.name not in used:          # waiting for drones again, not a link that went silent
                l.last_rx, l.radio = 0.0, None
        self.groups = {g: [s for s in ids if s not in gone] for g, ids in self.groups.items()}
        self.groups = {g: ids for g, ids in self.groups.items() if ids}
        self.save_registry()

    def only_local(self, sysid: int) -> bool:
        """Was this drone heard only from programs on this computer, as simulated drones are?
        Also true if it was not heard at all."""
        return all(isinstance(rem, tuple) and str(rem[0]).startswith("127.")
                   for _, rem, _ in self.routes.get(sysid, {}).values())

    def scope_ids(self, scope: dict | None) -> list[int]:
        """scope: {"type": "fleet"} | {"type": "group", "name": ..} | {"type": "drones", "ids": [..]}"""
        scope = scope or {"type": "fleet"}
        if scope.get("type") == "group":
            return [s for s in self.groups.get(scope.get("name"), []) if s in self.vehicles]
        if scope.get("type") == "drones":
            return [int(s) for s in scope.get("ids", []) if int(s) in self.vehicles]
        return sorted(self.vehicles)

    # ------------------------------------------------------------------ receive
    def _vehicle(self, sysid: int) -> Vehicle:
        v = self.vehicles.get(sysid)
        if v is None:
            reg = self.registry.get(str(sysid), {})
            v = Vehicle(sysid, name=reg.get("name", ""), group=reg.get("group", ""), profile=reg.get("profile", {}))
            if v.group:
                self.groups.setdefault(v.group, [])
                if sysid not in self.groups[v.group]:
                    self.groups[v.group].append(sysid)
            self.vehicles[sysid] = v
            self.event("info", f"New drone found: system ID {sysid}", sysid)
        return v

    def _on_message(self, link: Link, remote, msg):
        sysid = msg.get_srcSystem()
        compid = msg.get_srcComponent()
        if msg.get_type() == "RADIO_STATUS":
            self._radio_status(link, remote, msg)
            return
        if sysid in (0, 255) or compid not in (1,):   # ignore GCSs and non-autopilot components
            return
        t = msg.get_type()
        if t == "HEARTBEAT" and (msg.type == mavlink.MAV_TYPE_GCS or msg.autopilot == mavlink.MAV_AUTOPILOT_INVALID):
            return
        if sysid not in self.vehicles and t != "HEARTBEAT":
            return
        now = time.monotonic()
        v = self._vehicle(sysid)
        # routing table + per-link stats
        self.routes.setdefault(sysid, {})[link.name] = (link, remote, now)
        st = v.links.setdefault(link.name, LinkStat())
        seq = msg.get_seq()
        if st.last_seq is not None:
            gap = (seq - st.last_seq - 1) % 256
            if gap < 100:
                st.lost += gap
        st.last_seq = seq
        st.rx += 1
        st.last_heard = now
        st.sample(now)
        if v.last_heard and now - v.last_heard > 3:
            v.configured = False
            v.raw_position = v.home = None
            v.gps_time = v.pos_time = v.last_heartbeat = 0
            v.gps_fix = 0
            v.gps_track = None
            v.heading_valid = False
            v.prearm_ok = None
            v.landed_time = v.prearm_time = 0
            v.landed_state = 0
            v.accuracy_m = None
            v.trail.clear()
            v.texts.clear()
            self._last_pos_ms.pop(sysid, None)
        v.last_heard = now
        self._handle(v, msg, t)

    @staticmethod
    def _sik_dbm(x: int) -> float:
        return round(x / 1.9 - 127.0, 1)          # SiK reports RSSI and noise on this scale

    @staticmethod
    def _db_dbm(x: int) -> float | None:
        """DroneBridge (ESP32) reports either dBm as a signed byte or 0-100 % (its 'report RSSI in dBm' setting)."""
        if x in (0, 255):
            return None
        return float(x - 256) if x > 127 else round(x / 2 - 100, 1)

    def _radio_status(self, link: Link, remote, m):
        """A telemetry radio's own report. SiK radios send it as system 51 ('3'): local = the ground radio,
        rem = the radio on the drone. A DroneBridge ESP32 sends it with the drone's own system ID."""
        now = time.monotonic()
        src = m.get_srcSystem()
        if src == 51:
            info = {"src": "sik", "rssi": self._sik_dbm(m.rssi), "remrssi": self._sik_dbm(m.remrssi),
                    "margin": round((m.rssi - m.noise) / 1.9, 1), "remmargin": round((m.remrssi - m.remnoise) / 1.9, 1)}
        else:
            r, rr = self._db_dbm(m.rssi), self._db_dbm(m.remrssi)
            info = {"src": "dronebridge", "rssi": r, "remrssi": rr, "margin": None, "remmargin": None}
        info.update(t=now, txbuf=int(m.txbuf), rxerrors=int(m.rxerrors), fixed=int(m.fixed))
        link.radio = info
        targets = [src] if src in self.vehicles else \
            [s for s, routes in self.routes.items() if routes.get(link.name) and routes[link.name][1] == remote]
        for sysid in targets:
            st = self.vehicles[sysid].links.get(link.name) if sysid in self.vehicles else None
            if st:
                st.radio = info

    @staticmethod
    def radio_level(r: dict) -> tuple[str, str]:
        """How healthy a radio report looks: SiK by fade margin (signal above noise), Wi-Fi by signal strength."""
        if r["src"] == "sik":
            m = min(r["margin"], r["remmargin"])
            if m < 5:
                return "bad", f"radio fade margin only {m:.0f} dB"
            if m < 10:
                return "warn", f"radio fade margin {m:.0f} dB"
        else:
            vals = [x for x in (r["rssi"], r["remrssi"]) if x is not None]
            if vals:
                w = min(vals)
                if w < -85:
                    return "bad", f"Wi-Fi signal {w:.0f} dBm"
                if w < -75:
                    return "warn", f"Wi-Fi signal {w:.0f} dBm"
        if r["txbuf"] < 20:
            return "warn", "radio buffer nearly full (too much data)"
        return "ok", ""

    def link_health(self) -> list[dict]:
        """One line per link for the health strip: drones, packet rate, recent loss, radio signal,
        and a level (ok / warn / bad / idle) with the reason."""
        now = time.monotonic()
        out = []
        for l in self.links:
            info = l.info()
            # packet rate over the last few seconds
            h = l.rate_hist
            if not h or now - h[-1][0] >= 1.0:
                h.append((now, l.rx_packets))
            old = next((x for x in h if now - x[0] <= 5.0), h[0])
            pps = (l.rx_packets - old[1]) / (now - old[0]) if now - old[0] > 0.5 else 0.0
            drones = sorted(s for s, v in self.vehicles.items() if l.name in v.links and now - v.links[l.name].last_heard < 10)
            losses = [self.vehicles[s].links[l.name].recent_loss() for s in drones]
            radios = [self.vehicles[s].links[l.name].radio for s in drones]
            radios = [r for r in radios if r and now - r["t"] < 10]
            if not radios and getattr(l, "radio", None) and now - l.radio["t"] < 10:
                radios = [l.radio]
            loss = max(losses) if losses else 0.0
            rank = {"ok": 0, "warn": 1, "bad": 2}
            worst = max(radios, key=lambda r: rank[self.radio_level(r)[0]]) if radios else None
            age = info["age"]
            level, why = "ok", []
            if info["error"]:
                level, why = "bad", [info["error"]]
            elif age is None:
                level, why = "idle", ["nothing heard yet"]
            else:
                if age > 5:
                    level = "bad"; why.append(f"silent for {age:.0f} s")
                elif age > 2:
                    level = "warn"; why.append(f"quiet for {age:.0f} s")
                if loss >= 20:
                    level = "bad"; why.append(f"{loss:.0f}% packets lost")
                elif loss >= 5:
                    level = level if level == "bad" else "warn"; why.append(f"{loss:.0f}% packets lost")
                if worst:
                    rl, rw = self.radio_level(worst)
                    if rl != "ok":
                        level = "bad" if "bad" in (level, rl) else "warn"
                        why.append(rw)
            out.append({**info, "drones": drones, "pps": round(pps, 1), "loss": round(loss, 1),
                        "radio": {k: v for k, v in worst.items() if k != "t"} if worst else None,
                        "level": level, "why": "; ".join(why)})
        return out

    def _handle(self, v: Vehicle, m, t: str):
        if t == "HEARTBEAT":
            if m.type in (mavlink.MAV_TYPE_GCS,) or m.autopilot == mavlink.MAV_AUTOPILOT_INVALID:
                return
            old = v.mode
            v.mode = m.custom_mode
            v.armed = bool(m.base_mode & mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
            v.system_status = m.system_status
            v.last_heartbeat = time.monotonic()
            if old is not None and old != v.mode:
                external = v.mode != v.commanded_mode
                self.event("warn" if external else "info",
                           f"Mode {MODES.get(old, old)} → {MODES.get(v.mode, v.mode)}" + (" (not commanded by swarmctl)" if external else ""),
                           v.sysid)
                for cb in self.mode_listeners:
                    cb(v, old, v.mode, external)
            if old is None:
                v.commanded_mode = v.mode
            if not v.configured:
                v.configured = True
                v.last_stream_request = time.monotonic()
                asyncio.ensure_future(self._configure(v))
            elif (time.monotonic() - v.last_stream_request > 15 and
                  (time.monotonic() - v.pos_time > 3 or time.monotonic() - v.gps_time > 5 or time.monotonic() - v.landed_time > 3)):
                v.last_stream_request = time.monotonic()
                for msgid in (33, 24, 245):
                    self.send(v.sysid, self._cmd_msg(v.sysid, mavlink.MAV_CMD_SET_MESSAGE_INTERVAL,
                                                   (msgid, 1e6 / STREAMS[msgid])))
        elif t == "EXTENDED_SYS_STATE":
            v.landed_state = m.landed_state
            v.landed_time = time.monotonic()
        elif t == "GLOBAL_POSITION_INT":
            # two links deliver the same stream: never let an older sample overwrite a newer one
            last = self._last_pos_ms.get(v.sysid)
            if last is not None and 0 < (last - m.time_boot_ms) < 5000:
                return
            self._last_pos_ms[v.sysid] = m.time_boot_ms
            v.alt = m.relative_alt / 1000.0
            v.amsl = m.alt / 1000.0
            if not valid_position(m.lat, m.lon):
                v.pos_time = 0
                return
            v.lat, v.lon = m.lat / 1e7, m.lon / 1e7
            v.vx, v.vy, v.vz = m.vx / 100.0, m.vy / 100.0, m.vz / 100.0
            v.pos_time = time.monotonic()
            for f in self.relays.get(v.sysid, ()):   # e.g. onboard FOLLOW: followers need the leader's position
                if f != v.sysid:
                    self.send_raw(f, m.get_msgbuf())
            v.heading_valid = 0 <= m.hdg < 36000
            if v.heading_valid:
                v.heading = m.hdg / 100.0
            if v.airborne and (not v.trail or abs(v.trail[-1][0] - v.lat) + abs(v.trail[-1][1] - v.lon) > 2e-5):
                v.trail.append((v.lat, v.lon))
                del v.trail[:-400]
        elif t == "SYS_STATUS":
            v.voltage = m.voltage_battery / 1000.0 if m.voltage_battery != 65535 else None
            # ArduPilot doesn't report the cell count. Estimate it once (assumes at least ~3.6 V/cell
            # when first seen) and only re-estimate if the per-cell figure becomes impossible (> 4.45 V).
            if v.voltage and v.voltage > 2.5 and (not v.cells or v.voltage / v.cells > 4.45):
                v.cells = estimate_cells(v.voltage)
            v.battery_pct = m.battery_remaining if m.battery_remaining >= 0 else None
            PREARM = 0x10000000   # MAV_SYS_STATUS_PREARM_CHECK
            v.prearm_time = time.monotonic()
            v.prearm_ok = None
            if m.onboard_control_sensors_present & PREARM:
                v.prearm_ok = bool(m.onboard_control_sensors_health & PREARM)
        elif t == "GPS_RAW_INT":
            accuracy = getattr(m, "h_acc", 0)
            v.accuracy_m = accuracy / 1000 if 0 < accuracy < 0xFFFFFFFF else None
            v.gps_fix, v.sats = m.fix_type, m.satellites_visible
            v.gps_time = time.monotonic()
            v.raw_position = ((m.lat / 1e7, m.lon / 1e7)
                              if m.fix_type >= 3 and valid_position(m.lat, m.lon) else None)
            # GPS course is independent of yaw. Suppress unknown values and low-speed jitter.
            vel, cog = getattr(m, "vel", 65535), getattr(m, "cog", 65535)
            v.gps_track = cog / 100 if v.raw_position and 50 <= vel < 65535 and 0 <= cog < 36000 else None
        elif t == "VFR_HUD":
            v.groundspeed = m.groundspeed
        elif t == "MISSION_CURRENT":
            v.mission_seq = m.seq
            v.mission_total = getattr(m, "total", 0) or v.mission_total
        elif t == "MISSION_ITEM_REACHED":
            v.reached_seq = m.seq
        elif t == "HOME_POSITION":
            v.home = ((m.latitude / 1e7, m.longitude / 1e7)
                      if valid_position(m.latitude, m.longitude) else None)
        elif t == "STATUSTEXT":
            text = m.text if isinstance(m.text, str) else m.text.decode(errors="replace")
            text = text.rstrip("\x00")
            now = time.monotonic()
            if not any(tx == text and now - ts < 1.5 for ts, _, tx in v.texts[-5:]):   # same text via 2 links
                v.texts.append((now, m.severity, text))
                del v.texts[:-50]
                self.event("warn" if m.severity <= 4 else "info", text, v.sysid)
        elif t == "COMMAND_ACK":
            for f in self._ack_waiters.get((v.sysid, m.command), []):
                if not f.done():
                    f.set_result(m.result)
        elif t == "PARAM_VALUE":
            name = m.param_id if isinstance(m.param_id, str) else m.param_id.decode()
            name = name.rstrip("\x00")
            for f in self._param_waiters.get((v.sysid, name), []):
                if not f.done():
                    f.set_result(m.param_value)
        if t in ("MISSION_REQUEST", "MISSION_REQUEST_INT", "MISSION_ACK", "MISSION_COUNT", "MISSION_ITEM_INT"):
            q = self._mission_queues.get(v.sysid)
            if q is not None:
                q.put_nowait(m)
        for cb in self.listeners:
            cb(v, m)

    # ------------------------------------------------------------------ send
    def _routes_for(self, sysid: int, max_age: float = 10.0):
        now = time.monotonic()
        r = [(l, rem, ts) for (l, rem, ts) in self.routes.get(sysid, {}).values() if now - ts < max_age]
        return sorted(r, key=lambda x: -x[2])

    def send(self, sysid: int, msg, *, all_links: bool = False) -> bool:
        routes = self._routes_for(sysid)
        if not routes:
            return False
        if not all_links:
            # healthiest link: heard recently, lowest loss
            v = self.vehicles.get(sysid)
            def score(r):
                st = v.links.get(r[0].name) if v else None
                return (time.monotonic() - r[2] > 2.0, st.recent_loss() if st else 0)
            routes = [min(routes, key=score)]
        for link, remote, _ in routes:
            link.send(remote, msg)
        return True

    def send_raw(self, sysid: int, buf: bytes) -> bool:
        """Forward an already-packed MAVLink packet (keeps the original sender's system ID)."""
        routes = self._routes_for(sysid)
        if not routes:
            return False
        link, remote, _ = routes[0]
        link.send_raw(remote, bytes(buf))
        return True

    async def _gcs_heartbeat(self):
        hb = mavlink.MAVLink_heartbeat_message(mavlink.MAV_TYPE_GCS, mavlink.MAV_AUTOPILOT_INVALID, 0, 0, 0, 3)
        while True:
            for l in self.links:
                for r in l.remotes():
                    l.send(r, hb)
            await asyncio.sleep(1.0)

    async def _configure(self, v: Vehicle):
        """Ask a newly found drone for exactly the telemetry the swarm needs."""
        await asyncio.sleep(0.2)
        for msgid, hz in STREAMS.items():
            await self.command(v.sysid, mavlink.MAV_CMD_SET_MESSAGE_INTERVAL, msgid, 1e6 / hz, retries=2)
        for msgid in QUIET:
            self.send(v.sysid, self._cmd_msg(v.sysid, mavlink.MAV_CMD_SET_MESSAGE_INTERVAL, (msgid, -1)))
        await self.command(v.sysid, mavlink.MAV_CMD_REQUEST_MESSAGE, 242, retries=2)
        self.event("info", "Telemetry configured", v.sysid)
        if not v.failsafes or not v.failsafes.get("items"):
            from . import failsafes
            await asyncio.sleep(1.5)            # let a first SYS_STATUS set the cell count
            await failsafes.read(self, v)

    # ------------------------------------------------------------------ commands
    @staticmethod
    def _cmd_msg(sysid, cmd, params, confirmation=0):
        p = list(params) + [0] * (7 - len(params))
        return mavlink.MAVLink_command_long_message(sysid, 1, cmd, confirmation, *p)

    async def command(self, sysid: int, cmd: int, *params, retries: int = 3, timeout: float = 1.0,
                      emergency: bool = False) -> int | None:
        """COMMAND_LONG with ack and retries. Returns MAV_RESULT, or None on no reply."""
        key = (sysid, cmd)
        loop = asyncio.get_running_loop()
        for attempt in range(retries):
            fut = loop.create_future()
            self._ack_waiters.setdefault(key, []).append(fut)
            try:
                self.send(sysid, self._cmd_msg(sysid, cmd, params, attempt), all_links=emergency)
                deadline = loop.time() + timeout
                while True:
                    res = await asyncio.wait_for(asyncio.shield(fut), max(0.01, deadline - loop.time()))
                    if res != ACK_IN_PROGRESS:
                        return res
                    fut = loop.create_future()
                    self._ack_waiters[key].append(fut)
                    deadline = loop.time() + 5.0
            except asyncio.TimeoutError:
                continue
            finally:
                ws = self._ack_waiters.get(key, [])
                for f in list(ws):
                    if f.done() or f is fut:
                        ws.remove(f)
        return None

    async def set_current(self, sysid: int, seq: int, timeout: float = 4.0, passing: int = 0) -> bool:
        """Jump the drone's mission to item `seq` and confirm it from MISSION_CURRENT. `passing`: it may already
        be up to this many items further on by the time it reports, when `seq` is done at once."""
        v = self.vehicles[sysid]
        loop = asyncio.get_running_loop()
        deadline = loop.time() + timeout
        while loop.time() < deadline:
            self.send(sysid, mavlink.MAVLink_mission_set_current_message(sysid, 1, seq))
            for _ in range(10):
                await asyncio.sleep(0.1)
                if seq <= v.mission_seq <= seq + passing:
                    return True
        return False

    async def set_mode(self, sysid: int, mode: int, *, emergency: bool = False, timeout: float = 5.0) -> bool:
        """Change mode and confirm it from the drone's heartbeat."""
        v = self.vehicles[sysid]
        v.commanded_mode = mode
        loop = asyncio.get_running_loop()
        deadline = loop.time() + timeout
        while loop.time() < deadline:
            if v.mode == mode:
                return True
            res = await self.command(sysid, mavlink.MAV_CMD_DO_SET_MODE,
                                     mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, mode,
                                     retries=1, timeout=1.0, emergency=emergency)
            if res in (mavlink.MAV_RESULT_DENIED, mavlink.MAV_RESULT_FAILED, mavlink.MAV_RESULT_UNSUPPORTED):
                self.event("warn", f"Drone refused mode {MODES.get(mode, mode)}", sysid)
                return False
            t_end = loop.time() + 1.2
            while loop.time() < t_end:
                if v.mode == mode:
                    return True
                await asyncio.sleep(0.05)
        return v.mode == mode

    async def arm(self, sysid: int, arm: bool = True, force: bool = False, emergency: bool = False) -> bool:
        res = await self.command(sysid, mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 1 if arm else 0,
                                 21196 if force else 0, emergency=emergency)
        ok = res == mavlink.MAV_RESULT_ACCEPTED
        if ok:
            self.vehicles[sysid].armed = arm      # don't wait up to 1 s for the next heartbeat
        return ok

    async def takeoff(self, sysid: int, alt: float) -> bool:
        res = await self.command(sysid, mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, 0, 0, 0, 0, alt)
        return res == mavlink.MAV_RESULT_ACCEPTED

    def goto(self, sysid: int, lat: float, lon: float, alt: float, vel=None, yaw_deg: float | None = None):
        """Guided-mode target: position, optionally with velocity feed-forward (vn, ve, vd m/s)
        and a yaw. Fire and forget: stream it for live control."""
        mask = 0b0000_1111_1111_1000            # position only (ignore vel, accel, yaw, yaw rate)
        vn = ve = vd = 0.0
        if vel is not None:
            vn, ve, vd = vel
            mask &= ~0b0000_0000_0011_1000      # use velocity too
        yaw = 0.0
        if yaw_deg is not None:
            yaw = math.radians(yaw_deg)
            mask &= ~0b0000_0100_0000_0000      # use yaw
        msg = mavlink.MAVLink_set_position_target_global_int_message(
            0, sysid, 1, mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT, mask,
            int(lat * 1e7), int(lon * 1e7), alt, vn, ve, vd, 0, 0, 0, yaw, 0)
        return self.send(sysid, msg)

    async def set_rate(self, sysid: int, msgid: int, hz: float) -> bool:
        res = await self.command(sysid, mavlink.MAV_CMD_SET_MESSAGE_INTERVAL, msgid, 1e6 / hz, retries=2)
        return res == mavlink.MAV_RESULT_ACCEPTED

    async def set_speed(self, sysid: int, speed: float) -> bool:
        """Horizontal speed limit for GUIDED/AUTO (MAV_CMD_DO_CHANGE_SPEED)."""
        res = await self.command(sysid, mavlink.MAV_CMD_DO_CHANGE_SPEED, 1, speed, -1, 0)
        return res == mavlink.MAV_RESULT_ACCEPTED

    async def param_set(self, sysid: int, name: str, value: float, retries: int = 3) -> bool:
        key = (sysid, name)
        loop = asyncio.get_running_loop()
        for _ in range(retries):
            fut = loop.create_future()
            self._param_waiters.setdefault(key, []).append(fut)
            self.send(sysid, mavlink.MAVLink_param_set_message(sysid, 1, name.encode(), float(value),
                                                               mavlink.MAV_PARAM_TYPE_REAL32))
            try:
                got = await asyncio.wait_for(fut, 1.5)
                if abs(got - value) < 1e-3 * max(1.0, abs(value)):
                    return True
            except asyncio.TimeoutError:
                pass
            finally:
                self._param_waiters[key].remove(fut)
        return False

    async def param_get(self, sysid: int, name: str, retries: int = 3) -> float | None:
        key = (sysid, name)
        loop = asyncio.get_running_loop()
        for _ in range(retries):
            fut = loop.create_future()
            self._param_waiters.setdefault(key, []).append(fut)
            self.send(sysid, mavlink.MAVLink_param_request_read_message(sysid, 1, name.encode(), -1))
            try:
                return await asyncio.wait_for(fut, 1.5)
            except asyncio.TimeoutError:
                pass
            finally:
                self._param_waiters[key].remove(fut)
        return None

    # ------------------------------------------------------------------ missions
    async def upload_mission(self, sysid: int, items: list[tuple], mission_type: int = 0, progress=None) -> None:
        """Upload MISSION_ITEM_INT tuples (frame, command, p1..p4, x, y, z) with the
        MAVLink mission protocol. Raises CommandError on failure."""
        lock = self._mission_locks.setdefault(sysid, asyncio.Lock())
        async with lock:
            q: asyncio.Queue = asyncio.Queue()
            self._mission_queues[sysid] = q
            try:
                count_msg = mavlink.MAVLink_mission_count_message(sysid, 1, len(items), mission_type)
                last_sent = count_msg
                self.send(sysid, count_msg)
                tries = 0
                while True:
                    try:
                        m = await asyncio.wait_for(q.get(), 1.5)
                    except asyncio.TimeoutError:
                        tries += 1
                        if tries > 6:
                            raise CommandError("upload timed out")
                        self.send(sysid, last_sent)
                        continue
                    if getattr(m, "mission_type", 0) != mission_type:
                        continue
                    t = m.get_type()
                    if t in ("MISSION_REQUEST_INT", "MISSION_REQUEST"):
                        if m.seq >= len(items):
                            continue
                        f, c, p1, p2, p3, p4, x, y, z = items[m.seq]
                        last_sent = mavlink.MAVLink_mission_item_int_message(
                            sysid, 1, m.seq, f, c, 0, 1, p1, p2, p3, p4, x, y, z, mission_type)
                        self.send(sysid, last_sent)
                        tries = 0
                        if progress:
                            progress(m.seq + 1, len(items))
                    elif t == "MISSION_ACK":
                        if m.type == mavlink.MAV_MISSION_ACCEPTED:
                            return
                        bad = getattr(last_sent, "command", None)
                        raise CommandError(f"drone rejected mission: {MISSION_ERRORS.get(m.type, f'code {m.type}')}" +
                                           (f" at item {last_sent.seq} ({command_label(bad)})" if bad else ""))
            finally:
                self._mission_queues.pop(sysid, None)

    async def download_mission(self, sysid: int, mission_type: int = 0, progress=None) -> list[tuple]:
        lock = self._mission_locks.setdefault(sysid, asyncio.Lock())
        async with lock:
            q: asyncio.Queue = asyncio.Queue()
            self._mission_queues[sysid] = q
            try:
                async def ask(msg, want, seq=None):
                    for _ in range(6):
                        self.send(sysid, msg)
                        t_end = asyncio.get_running_loop().time() + 1.5
                        while True:
                            left = t_end - asyncio.get_running_loop().time()
                            if left <= 0:
                                break
                            try:
                                m = await asyncio.wait_for(q.get(), left)
                            except asyncio.TimeoutError:
                                break
                            if m.get_type() == want and getattr(m, "mission_type", 0) == mission_type and \
                                    (seq is None or m.seq == seq):
                                return m
                    raise CommandError("download timed out")
                cm = await ask(mavlink.MAVLink_mission_request_list_message(sysid, 1, mission_type), "MISSION_COUNT")
                out = []
                for s in range(cm.count):
                    it = await ask(mavlink.MAVLink_mission_request_int_message(sysid, 1, s, mission_type),
                                   "MISSION_ITEM_INT", s)
                    out.append((it.frame, it.command, it.param1, it.param2, it.param3, it.param4, it.x, it.y, it.z))
                    if progress:
                        progress(s + 1, cm.count)
                self.send(sysid, mavlink.MAVLink_mission_ack_message(sysid, 1, 0, mission_type))
                return out
            finally:
                self._mission_queues.pop(sysid, None)
