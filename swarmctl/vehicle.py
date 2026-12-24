"""Per-drone state, as the ground station knows it."""
from __future__ import annotations

import math
import time
from collections import deque
from dataclasses import dataclass, field

# ArduCopter custom modes
MODES = {0: "STABILIZE", 1: "ACRO", 2: "ALT_HOLD", 3: "AUTO", 4: "GUIDED", 5: "LOITER", 6: "RTL", 7: "CIRCLE",
         9: "LAND", 11: "DRIFT", 13: "SPORT", 14: "FLIP", 15: "AUTOTUNE", 16: "POSHOLD", 17: "BRAKE",
         18: "THROW", 19: "AVOID_ADSB", 20: "GUIDED_NOGPS", 21: "SMART_RTL", 22: "FLOWHOLD", 23: "FOLLOW",
         24: "ZIGZAG", 25: "SYSTEMID", 26: "AUTOROTATE", 27: "AUTO_RTL"}
MODE_IDS = {v: k for k, v in MODES.items()}

AUTO, GUIDED, LOITER, RTL, LAND, BRAKE, FOLLOW = 3, 4, 5, 6, 9, 17, 23
HOLD_MODES = {LOITER, BRAKE}



def estimate_cells(voltage: float) -> int:
    """LiPo cell count from pack voltage, right for any pack above ~3.6 V/cell (HV up to 4.35 V)."""
    return max(1, math.ceil(voltage / 4.35))

@dataclass
class LinkStat:
    last_heard: float = 0.0
    rx: int = 0
    lost: int = 0
    last_seq: int | None = None

    hist: deque = field(default_factory=lambda: deque(maxlen=16))   # (t, rx, lost), one sample a second
    radio: dict | None = None          # last RADIO_STATUS heard for this drone on this link (SiK radios)

    def loss_pct(self) -> float:
        total = self.rx + self.lost
        return 100.0 * self.lost / total if total else 0.0

    def sample(self, now: float):
        if not self.hist or now - self.hist[-1][0] >= 1.0:
            self.hist.append((now, self.rx, self.lost))

    def recent_loss(self, window: float = 10.0) -> float:
        """Packets lost over about the last `window` seconds, in percent (not since start-up)."""
        if not self.hist:
            return 0.0
        now = time.monotonic()
        old = next((h for h in self.hist if now - h[0] <= window), self.hist[0])
        rx, lost = self.rx - old[1], self.lost - old[2]
        return 100.0 * lost / (rx + lost) if rx + lost else 0.0


@dataclass
class Vehicle:
    sysid: int
    name: str = ""
    group: str = ""
    profile: dict = field(default_factory=dict)        # payload, endurance_min, notes...

    # telemetry
    mode: int | None = None
    armed: bool = False
    landed_state: int = 0
    landed_time: float = 0
    accuracy_m: float | None = None
    prearm_time: float = 0
    system_status: int = 0
    lat: float | None = None
    lon: float | None = None
    alt: float = 0.0                                   # m above home
    heading: float = 0.0
    heading_valid: bool = False
    gps_track: float | None = None
    vx: float = 0.0                                    # m/s north
    vy: float = 0.0                                    # m/s east
    vz: float = 0.0                                    # m/s down
    pos_time: float = 0.0                              # monotonic time the position arrived
    raw_position: tuple[float, float] | None = None
    gps_time: float = 0.0
    last_stream_request: float = 0.0
    amsl: float = 0.0                                  # m above sea level
    groundspeed: float = 0.0
    battery_pct: int | None = None
    voltage: float | None = None
    failsafes: dict | None = None                     # failsafe settings check (failsafes.py)
    cells: int | None = None                          # LiPo cell count, estimated from the pack voltage
    gps_fix: int = 0
    prearm_ok: bool | None = None                      # ArduPilot pre-arm checks passing
    sats: int = 0
    home: tuple[float, float] | None = None
    mission_seq: int = 0
    mission_total: int = 0
    reached_seq: int = -1
    first_seen: float = field(default_factory=time.monotonic)
    last_heartbeat: float = 0.0
    last_heard: float = 0.0
    links: dict[str, LinkStat] = field(default_factory=dict)
    texts: list[tuple[float, int, str]] = field(default_factory=list)
    configured: bool = False

    # control state
    commanded_mode: int | None = None
    paused: bool = False
    paused_from: int | None = None
    excluded: str = ""                                 # reason it was removed from its task
    task: str | None = None                            # layer id it is flying
    task_state: str = ""
    behavior: str | None = None                        # id of the behavior (formation...) flying it
    took_off: bool = False                               # assigned/uploaded/armed/taking_off/executing/returning/landed
    trail: list[tuple[float, float]] = field(default_factory=list)
    photos: list[tuple] = field(default_factory=list)  # (id, lat, lon, height, time) of every photo it reported
    sirb_photos: bool = False                          # SIRB is triggering this drone's camera (see route.py)

    @property
    def connected(self) -> bool:
        return time.monotonic() - self.last_heard < 3.0

    @property
    def flight_state(self) -> str:
        now = time.monotonic()
        if not self.connected:
            return "Disconnected"
        if not self.last_heartbeat or now - self.last_heartbeat > 4 or not self.landed_time or now - self.landed_time > 3:
            return "State unknown"
        # MAV_LANDED_STATE. Disarm alone never proves touchdown.
        if self.landed_state == 1:
            return "Armed" if self.armed else "Grounded"
        if self.armed:
            return {2: "Flying", 3: "Taking off", 4: "Landing"}.get(self.landed_state, "State unknown")
        return "State unknown"

    @property
    def airborne(self) -> bool:
        return self.flight_state in ("Flying", "Taking off", "Landing")

    @property
    def grounded(self) -> bool:
        return self.flight_state in ("Grounded", "Armed")

    def launch_problem(self):
        if reason := self.position_problem():
            return reason
        if not self.grounded:
            return "already flying" if self.airborne else "Waiting for confirmed ground state"
        if not self.armed:
            if self.prearm_ok is False:
                return "pre-arm checks failing"
            if not self.prearm_ok or time.monotonic() - self.prearm_time > 5:
                return "Waiting for pre-arm checks"
        return ""

    @property
    def mode_name(self) -> str:
        return MODES.get(self.mode, str(self.mode)) if self.mode is not None else "?"

    def position_problem(self):
        now = time.monotonic()
        if not self.connected or not self.last_heartbeat or now - self.last_heartbeat > 4:
            return "Waiting for heartbeat"
        if not self.gps_time or now - self.gps_time > 5:
            return "Waiting for GPS updates"
        if self.gps_fix < 3:
            return "Waiting for 3D GPS fix"
        if self.lat is None or self.lon is None or not self.pos_time:
            return "Waiting for autopilot position"
        if now - self.pos_time > 3:
            return "Autopilot position stale"
        return ""

    def to_dict(self) -> dict:
        now = time.monotonic()
        recent = next((text for ts, _, text in reversed(self.texts)
                       if now - ts < 45 and text.lower().startswith("prearm:")), "")
        return {
            "prearm_reason": recent if self.connected and self.prearm_ok is False and not self.armed else "",
            "sysid": self.sysid, "name": self.name or f"Drone {self.sysid}", "group": self.group,
            "profile": self.profile, "mode": self.mode_name, "armed": self.armed,
            "lat": self.lat, "lon": self.lon, "amsl": round(self.amsl, 1) if self.pos_time else None, "alt": round(self.alt, 1), "heading": round(self.heading),
            "groundspeed": round(self.groundspeed, 1), "battery": self.battery_pct,
            "voltage": round(self.voltage, 2) if self.voltage else None,
            "failsafes": self.failsafes, "cells": self.cells, "cell_v": round(self.voltage / self.cells, 2) if self.voltage and self.cells else None, "gps_fix": self.gps_fix, "prearm_ok": self.prearm_ok, "sats": self.sats,
            "flight_state": self.flight_state,
            "armed_known": self.connected and bool(self.last_heartbeat) and now - self.last_heartbeat <= 4,
            "accuracy_m": self.accuracy_m if self.connected and self.raw_position and now - self.gps_time <= 5 else None,
            "message_version": self.texts[-1][0] if self.texts else 0,
            "position_problem": self.position_problem(),
            "heading_valid": self.heading_valid and self.connected and bool(self.pos_time) and now - self.pos_time <= 3,
            "gps_track": self.gps_track if self.connected and now - self.gps_time <= 2 else None,
            "position_age": round(now - self.pos_time, 1) if self.pos_time else None,
            "raw_position": self.raw_position if self.connected and now - self.gps_time <= 5 else None,
            "home": self.home, "mission_seq": self.mission_seq, "mission_total": self.mission_total,
            "connected": self.connected, "age": round(now - self.last_heard, 1) if self.last_heard else None,
            "links": {k: {"age": round(now - s.last_heard, 1), "loss": round(s.recent_loss(), 1),
                          **({"radio": s.radio} if s.radio and now - s.radio["t"] < 10 else {})} for k, s in self.links.items()},
            "paused": self.paused, "paused_from": MODES.get(self.paused_from) if self.paused_from is not None else None,
            "excluded": self.excluded, "task": self.task, "task_state": self.task_state, "behavior": self.behavior,
            "text": self.texts[-1][2] if self.texts else "", "photos": len(self.photos),
        }
