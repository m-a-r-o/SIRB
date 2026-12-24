"""Lightweight fake ArduCopter fleet that speaks MAVLink 2 over UDP.

It is not a flight simulator: it models just enough ArduCopter behaviour
(modes, arming, takeoff, guided targets, AUTO missions, camera and other mission
commands, fences, RTL, battery)
to exercise the ground station, and is cheap enough to run 100 of them.
For real-firmware testing use ArduPilot SITL instead.

    python -m swarmctl.simulator --count 5
    python -m swarmctl.simulator --count 5 --dual         # every drone on two links
    python -m swarmctl.simulator --count 100 --speedup 5
"""
from __future__ import annotations

import argparse
import asyncio
import math
import os
import random
import time
from types import SimpleNamespace

os.environ.setdefault("MAVLINK20", "1")
from pymavlink.dialects.v20 import ardupilotmega as mavlink  # noqa: E402
from shapely.geometry import Point, Polygon  # noqa: E402

from . import commands as cmds  # noqa: E402

STABILIZE, ALT_HOLD, AUTO, GUIDED, LOITER, RTL, LAND, BRAKE, FOLLOW = 0, 2, 3, 4, 5, 6, 9, 17, 23
DO_COMMANDS = {i for i in cmds.CATALOGUE if not cmds.is_nav(i)}
KNOWN_MODES = {0, 2, 3, 4, 5, 6, 9, 17, 23}
EARTH_R = 6378137.0


class _Proto(asyncio.DatagramProtocol):
    def __init__(self, link):
        self.link = link

    def datagram_received(self, data, addr):
        self.link.on_bytes(data)


class Link:
    """One radio/WiFi link of a fake drone: a UDP socket that talks to a GCS address."""

    def __init__(self, copter, gcs):
        self.copter = copter
        self.gcs = gcs
        self.mav = mavlink.MAVLink(None, srcSystem=copter.sysid, srcComponent=1)
        self.mav.robust_parsing = True
        self.transport = None
        self.up = True
        self.drop = 0.0           # fraction of packets lost on the way, for testing
        # a SiK radio talks with its own MAVLink id (51, 68) and sends RADIO_STATUS about once a second
        self.radio_mav = mavlink.MAVLink(None, srcSystem=51, srcComponent=68)

    async def open(self):
        loop = asyncio.get_running_loop()
        self.transport, _ = await loop.create_datagram_endpoint(lambda: _Proto(self), local_addr=("0.0.0.0", 0))

    def on_bytes(self, data):
        if not self.up:
            return
        for m in self.mav.parse_buffer(data) or []:
            tgt = getattr(m, "target_system", None)
            if tgt not in (None, 0, self.copter.sysid):
                continue
            self.copter.handle(m, self)

    def send(self, msg):
        if self.up and self.transport:
            data = msg.pack(self.mav)          # packed even when dropped, so the sequence number moves on
            self.mav.seq = (self.mav.seq + 1) % 256
            if self.drop and random.random() < self.drop:
                return
            self.transport.sendto(data, self.gcs)


class FakeCopter:
    def __init__(self, sysid, home, gcs_addrs, speedup=1.0, endurance_min=20.0):
        self.sysid = sysid
        self.home = home  # lat, lon
        self.links = [Link(self, g) for g in gcs_addrs]
        self.radio_status = True       # report a SiK-style RADIO_STATUS on the first link
        self.speedup = speedup
        self.x = self.y = self.z = 0.0          # m east, north, up from home
        self.heading = 0.0
        self.mode = STABILIZE
        self.armed = False
        self.speed = 10.0
        self.target = None                      # (x, y, z)
        self.takeoff_alt = None                 # as ArduCopter: landed state TAKEOFF for the whole climb
        self.battery = 100.0
        self.endurance_s = endurance_min * 60
        self.mission = {0: [], 1: []}           # mission_type -> items
        self.seq = 0
        self.mission_running = False
        self.auto_paused = False                # DO_PAUSE_CONTINUE: standing still in AUTO
        self.rtl_phase = None
        self.fence_was_breached = False         # ArduPilot acts only on a NEW breach
        self.recovery_until = 0.0               # manual-recovery window after a mode change
        self.params = {"RTL_ALT": 1500.0, "FENCE_ENABLE": 0.0, "BATT_LOW_PCT": 20.0, "WPNAV_SPEED": 1000.0, "LOIT_SPEED": 1250.0,
                       "SYSID_THISMAV": float(sysid),
                       # ArduCopter-like failsafe settings (see failsafes.py)
                       "FS_THR_ENABLE": 1.0, "FS_GCS_ENABLE": 1.0, "BATT_FS_LOW_ACT": 2.0, "BATT_FS_CRT_ACT": 1.0,
                       "BATT_LOW_VOLT": 10.5, "BATT_CRT_VOLT": 9.9, "BATT_LOW_MAH": 0.0, "BATT_CRT_MAH": 0.0, "THR_DZ": 100.0,
                       "FENCE_TYPE": 4.0, "FENCE_ACTION": 1.0, "FENCE_ALT_MAX": 100.0, "FENCE_RADIUS": 300.0}
        # a camera on a gimbal, a free servo output (9) and one relay, so camera commands can be practised
        self.params |= {"CAM1_TYPE": 6.0, "CAM1_INTRVAL_MIN": 0.0, "CAM_MAX_ROLL": 0.0, "CAM_AUTO_ONLY": 0.0, "MNT1_TYPE": 6.0}
        self.params |= {f"SERVO{n}_FUNCTION": {1: 33.0, 2: 34.0, 3: 35.0, 4: 36.0}.get(n, 0.0) for n in range(1, 17)}
        self.params |= {f"RELAY{n}_FUNCTION": float(n == 1) for n in range(1, 7)}
        self.params |= {f"RELAY{n}_PIN": 54.0 if n == 1 else -1.0 for n in range(1, 7)}
        self.hold_t = 0.0
        self.t = 0.0                            # simulated seconds since start
        self.photos = []                        # (t, lat, lon, height, mission item) of every photo taken
        self.cam_dist = 0.0                     # photo every so many metres (0 = off)
        self.cam_time = None                    # [seconds between photos, photos left or -1]
        self.cam_last = None                    # (t, x, y) of the last photo, or where the distance started
        self.video = False
        self.servos, self.relays = {}, {}
        self.gimbal = (0.0, 0.0)                # pitch, yaw
        self.look = None                        # (x, y) the nose is kept pointed at
        self.yaw_to = None                      # heading held until the next waypoint
        self.dos = []                           # commands to run while flying to the next waypoint
        self.jumps = {}                         # DO_JUMP item -> times already repeated
        self.done_commands = []                 # every mission command run, for tests: (t, command, p1..p4)
        self.corrupt = None                     # test hook: callable(item) -> item changed on read-back
        self.intervals = {0: 1.0, 245: 0.5, 33: 0.25, 1: 1.0, 24: 1.0, 74: 1.0, 42: 1.0}
        self.last_sent = {}
        self.upload = None                      # (mission_type, count, items, link)
        self.status_texts = []
        self.phase = random.random()
        self.vel = (0.0, 0.0, 0.0)              # m/s north, east, up (measured from motion)
        self.ff = None                          # GUIDED velocity feed-forward (vn, ve, vu)
        self.lead = None                        # FOLLOW: (time, x, y, z, vn, ve, hdg) of the leader

    # -- geometry ---------------------------------------------------------- #
    def ll(self, x=None, y=None):
        x = self.x if x is None else x
        y = self.y if y is None else y
        lat = self.home[0] + math.degrees(y / EARTH_R)
        lon = self.home[1] + math.degrees(x / (EARTH_R * math.cos(math.radians(self.home[0]))))
        return lat, lon

    def xy(self, lat, lon):
        x = math.radians(lon - self.home[1]) * EARTH_R * math.cos(math.radians(self.home[0]))
        y = math.radians(lat - self.home[0]) * EARTH_R
        return x, y

    @property
    def airborne(self):
        return self.z > 0.3

    # -- outgoing ------------------------------------------------------------ #
    def send_all(self, msg):
        for l in self.links:
            l.send(msg)

    def text(self, s, severity=6):
        self.send_all(mavlink.MAVLink_statustext_message(severity, s.encode()[:50]))

    def ack(self, link, cmd, result):
        link.send(mavlink.MAVLink_command_ack_message(cmd, result, 0, 0, 255, 190))

    def stream(self, now):
        now += self.phase          # real drones aren't synchronised: spread their streams out
        for msgid, iv in self.intervals.items():
            if iv <= 0 or now - self.last_sent.get(msgid, 0) < iv:
                continue
            self.last_sent[msgid] = now
            m = self.make(msgid)
            if m is not None:
                self.send_all(m)
        if self.radio_status and now - self.last_sent.get("radio", 0) >= 1.0:
            self.last_sent["radio"] = now
            l = self.links[0]
            if l.up and l.transport:
                # signal falls off with distance from launch, like a real radio (about -45 dBm close in)
                d = math.hypot(self.x, self.y, self.z)
                dbm = -45.0 - 20 * math.log10(max(d, 10) / 10)
                noise = -110.0
                to = lambda x: max(0, min(255, int(round((x + 127) * 1.9))))
                m = mavlink.MAVLink_radio_status_message(to(dbm), to(dbm - 2), 80, to(noise), to(noise), 0, 0)
                l.transport.sendto(m.pack(l.radio_mav), l.gcs)
                l.radio_mav.seq = (l.radio_mav.seq + 1) % 256

    def make(self, msgid):
        lat, lon = self.ll()
        if msgid == 0:
            base = mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED | (mavlink.MAV_MODE_FLAG_SAFETY_ARMED if self.armed else 0)
            st = mavlink.MAV_STATE_ACTIVE if self.armed else mavlink.MAV_STATE_STANDBY
            return mavlink.MAVLink_heartbeat_message(mavlink.MAV_TYPE_QUADROTOR, mavlink.MAV_AUTOPILOT_ARDUPILOTMEGA,
                                                     base, self.mode, st, 3)
        if msgid == 245:
            state = 1
            if self.takeoff_alt is not None and (self.z >= self.takeoff_alt - 0.5 or self.mode not in (GUIDED, AUTO)):
                self.takeoff_alt = None             # climb finished (or interrupted): IN_AIR from here on
            if self.z > 0:
                climbing = self.takeoff_alt is not None and self.mode in (GUIDED, AUTO) and self.z < self.takeoff_alt - 0.5
                state = 4 if self.mode == LAND else 3 if climbing or (self.z <= .3 and self.vel[2] > 0) else 2
            return mavlink.MAVLink_extended_sys_state_message(0, state)
        if msgid == 33:
            return mavlink.MAVLink_global_position_int_message(
                int(time.monotonic() * 1000) & 0xFFFFFFFF, int(lat * 1e7), int(lon * 1e7),
                int((self.z + 580) * 1000), int(self.z * 1000), int(self.vel[0] * 100), int(self.vel[1] * 100),
                int(-self.vel[2] * 100), int(self.heading * 100) % 36000)
        if msgid == 1:
            volt = int((12.6 - (100 - self.battery) * 0.03) * 1000)
            pre = 0x10000000  # pre-arm checks pass once battery is above the low level
            health = pre if self.battery > self.params["BATT_LOW_PCT"] else 0
            return mavlink.MAVLink_sys_status_message(pre, pre, health, 500, volt, 1000, int(self.battery), 0, 0, 0, 0, 0, 0)
        if msgid == 24:
            speed = int(math.hypot(*self.vel[:2]) * 100)
            course = int(math.degrees(math.atan2(self.vel[1], self.vel[0])) * 100) % 36000
            return mavlink.MAVLink_gps_raw_int_message(int(time.time() * 1e6), 3, int(lat * 1e7), int(lon * 1e7),
                                                       int((self.z + 580) * 1000), 80, 120, speed, course if speed else 65535, 14)
        if msgid == 74:
            gs = math.hypot(self.vel[0], self.vel[1])
            return mavlink.MAVLink_vfr_hud_message(gs, gs, int(self.heading), 0, self.z, self.vel[2])
        if msgid == 42:
            n = len(self.mission[0])
            return mavlink.MAVLink_mission_current_message(self.seq, n, 0, 0)
        if msgid == 242:
            return mavlink.MAVLink_home_position_message(int(self.home[0] * 1e7), int(self.home[1] * 1e7), 580000,
                                                         0, 0, 0, [1, 0, 0, 0], 0, 0, 0)
        return None

    # -- incoming ------------------------------------------------------------ #
    def handle(self, m, link):
        t = m.get_type()
        if t == "COMMAND_LONG":
            self.command(m, link)
        elif t == "SET_MODE":
            self.set_mode(m.custom_mode)
        elif t == "MISSION_SET_CURRENT":
            if 0 < m.seq < len(self.mission[0]):
                self.load(m.seq)
                self.send_all(mavlink.MAVLink_mission_current_message(self.seq, len(self.mission[0]) - 1, 0, 0))
        elif t == "SET_POSITION_TARGET_GLOBAL_INT":
            if self.mode == GUIDED and self.armed:
                if self.params.get("FENCE_ENABLE") and self.fence_breached(m.lat_int / 1e7, m.lon_int / 1e7):
                    return                       # ArduCopter refuses guided destinations outside the fence
                x, y = self.xy(m.lat_int / 1e7, m.lon_int / 1e7)
                self.target = (x, y, m.alt)
                self.ff = None if m.type_mask & 0b111000 else (m.vx, m.vy, -m.vz)
                self.target_time = time.monotonic()
        elif t == "GLOBAL_POSITION_INT" and m.get_srcSystem() == int(self.params.get("FOLL_SYSID", -1)):
            # a relayed leader position (onboard FOLLOW mode)
            x, y = self.xy(m.lat / 1e7, m.lon / 1e7)
            self.lead = (time.monotonic(), x, y, m.relative_alt / 1000.0, m.vx / 100.0, m.vy / 100.0, m.hdg / 100.0)
        elif t == "PARAM_SET":
            name = m.param_id if isinstance(m.param_id, str) else m.param_id.decode()
            self.params[name] = float(m.param_value)
            if name == "WPNAV_SPEED":
                self.speed = float(m.param_value) / 100.0
            link.send(mavlink.MAVLink_param_value_message(name.encode(), m.param_value, 9, len(self.params), 0))
        elif t == "PARAM_REQUEST_READ":
            name = m.param_id if isinstance(m.param_id, str) else m.param_id.decode()
            if name in self.params:
                link.send(mavlink.MAVLink_param_value_message(name.encode(), self.params[name], 9, len(self.params), 0))
        elif t == "MISSION_COUNT":
            self.upload = [m.mission_type, m.count, [], link]
            if m.count == 0:
                self.mission[m.mission_type] = []
                link.send(mavlink.MAVLink_mission_ack_message(255, 190, 0, m.mission_type))
                self.upload = None
            else:
                link.send(mavlink.MAVLink_mission_request_int_message(255, 190, 0, m.mission_type))
        elif t == "MISSION_ITEM_INT" and self.upload:
            mt, count, got, ulink = self.upload
            if m.seq == len(got):
                got.append(m)
            refused = 0 if mt or m.command in cmds.CATALOGUE else 3        # MAV_MISSION_UNSUPPORTED
            if refused:
                ulink.send(mavlink.MAVLink_mission_ack_message(255, 190, refused, mt))
                self.upload = None
            elif len(got) < count:
                ulink.send(mavlink.MAVLink_mission_request_int_message(255, 190, len(got), mt))
            else:
                self.mission[mt] = got if mt else [self.as_stored(i) for i in got]
                if mt == 0:
                    self.seq = 0
                    self.mission_running = False
                ulink.send(mavlink.MAVLink_mission_ack_message(255, 190, 0, mt))
                self.upload = None
        elif t == "MISSION_REQUEST_LIST":
            link.send(mavlink.MAVLink_mission_count_message(255, 190, len(self.mission[m.mission_type]), m.mission_type))
        elif t in ("MISSION_REQUEST_INT", "MISSION_REQUEST"):
            items = self.mission[m.mission_type]
            if m.seq < len(items):
                it = items[m.seq]
                if self.corrupt:
                    it = self.corrupt(it)
                link.send(mavlink.MAVLink_mission_item_int_message(
                    255, 190, it.seq, it.frame, it.command, 0, it.autocontinue, it.param1, it.param2, it.param3,
                    it.param4, it.x, it.y, it.z, m.mission_type))

    def command(self, m, link):
        c = m.command
        if c == mavlink.MAV_CMD_DO_SET_MODE:
            self.ack(link, c, 0 if self.set_mode(int(m.param2)) else 4)
        elif c == mavlink.MAV_CMD_COMPONENT_ARM_DISARM:
            if m.param1 == 1:
                ok = (not self.armed and not self.airborne and self.mode in (GUIDED, LOITER, STABILIZE, ALT_HOLD)
                      and self.battery > self.params["BATT_LOW_PCT"])
                if ok:
                    self.armed = True
                self.ack(link, c, 0 if ok else 4)
            else:
                ok = not self.airborne or m.param2 == 21196
                if ok:
                    self.disarm()
                self.ack(link, c, 0 if ok else 4)
        elif c == mavlink.MAV_CMD_NAV_TAKEOFF:
            ok = self.mode == GUIDED and self.armed and not self.airborne
            if ok:
                self.target = (self.x, self.y, m.param7)
                self.takeoff_alt = m.param7
            self.ack(link, c, 0 if ok else 4)
        elif c == mavlink.MAV_CMD_DO_CHANGE_SPEED:
            if m.param2 > 0:
                self.speed = m.param2
            self.ack(link, c, 0)
        elif c == mavlink.MAV_CMD_DO_PAUSE_CONTINUE:      # stop in place, or carry on, without leaving AUTO
            ok = self.mode == AUTO and self.mission_running and (
                m.param1 == 1 or (self.seq < len(self.mission[0]) and self.mission[0][self.seq].command == 16))
            if ok:
                self.auto_paused = m.param1 == 0
            self.ack(link, c, 0 if ok else 4)
        elif c == mavlink.MAV_CMD_MISSION_START:
            ok = self.mode == AUTO and self.armed and len(self.mission[0]) > 1
            if ok and not self.mission_running:      # as ArduCopter: a mission that is already running carries on
                self.mission_running = True
                self.jumps = {}
                self.load(1)
            self.ack(link, c, 0 if ok else 4)
        elif c == mavlink.MAV_CMD_SET_MESSAGE_INTERVAL:
            iv = m.param2
            self.intervals[int(m.param1)] = 0 if iv < 0 else (1.0 if iv == 0 else iv / 1e6)
            self.ack(link, c, 0)
        elif c == mavlink.MAV_CMD_REQUEST_MESSAGE:
            msg = self.make(int(m.param1))
            self.ack(link, c, 0 if msg else 3)
            if msg:
                link.send(msg)
        elif c in DO_COMMANDS and c != 177:
            x, y = m.param5, m.param6
            if c in (195, 201):
                x, y = x * 1e7, y * 1e7
            self.do_command(SimpleNamespace(command=c, param1=m.param1, param2=m.param2, param3=m.param3, param4=m.param4,
                                            x=x, y=y, z=m.param7))
            self.ack(link, c, 0)
        else:
            self.ack(link, c, 3)  # unsupported

    def set_mode(self, mode):
        if mode not in KNOWN_MODES:
            return False
        if mode == AUTO and len(self.mission[0]) <= 1:
            return False
        if mode == FOLLOW and not self.params.get("FOLL_ENABLE"):
            self.text("Set FOLL_ENABLE = 1", 4)
            return False
        prev = self.mode
        self.mode = mode
        self.auto_paused = self.auto_paused and mode == prev
        if self.fence_was_breached and mode != prev:
            # as ArduCopter: a mode change during a breach starts a manual recovery; the fence
            # only acts again on a new breach (after coming back inside), never repeatedly
            self.recovery_until = time.monotonic() + 10.0
            self.text("Manual recovery started", 6)
        if mode in (LOITER, BRAKE, ALT_HOLD, STABILIZE):
            self.target = (self.x, self.y, self.z) if self.airborne else None
        elif mode == GUIDED:
            self.target = (self.x, self.y, self.z) if self.airborne else None
            self.ff = None
        elif mode == RTL:
            self.rtl_phase = "climb"
        elif mode == AUTO:
            if prev != AUTO:                    # as ArduCopter: AUTO starts at the default speed, looking ahead
                self.speed, self.look = self.params["WPNAV_SPEED"] / 100.0, None
            # ArduCopter resumes the current mission item when re-entering AUTO in flight
            if self.airborne and self.seq > 0:
                self.mission_running = True
        return True

    def disarm(self):
        self.armed = False
        self.mission_running = False
        self.target = None

    # -- physics ------------------------------------------------------------- #
    def fly_to(self, tx, ty, tz, dt, vmax=None):
        dx, dy = tx - self.x, ty - self.y
        d = math.hypot(dx, dy)
        step = (vmax or self.speed) * dt
        if d > 0.01:
            self.heading = (math.degrees(math.atan2(dx, dy)) + 360) % 360
            if self.yaw_to is not None:
                self.heading = self.yaw_to
            elif self.look:
                self.heading = (math.degrees(math.atan2(self.look[0] - self.x, self.look[1] - self.y)) + 360) % 360
            f = min(1.0, step / d)
            self.x += dx * f
            self.y += dy * f
        dz = tz - self.z
        vz = 2.5 if dz > 0 else 1.5
        self.z += max(-vz * dt, min(vz * dt, dz))
        return math.hypot(tx - self.x, ty - self.y) < 1.5 and abs(tz - self.z) < 0.5

    def land_step(self, dt):
        self.z = max(0.0, self.z - 1.0 * dt)
        if self.z <= 0.0 and self.armed:
            self.disarm()
            self.text("Landed, disarmed")

    def step(self, dt):
        x0, y0, z0 = self.x, self.y, self.z
        # short steps while photos are being taken, so they land where they should at any simulation speed
        n = max(1, math.ceil(dt / 0.02)) if self.armed and (self.mode == AUTO or self.cam_dist or self.cam_time) else 1
        for _ in range(min(n, 200)):
            self.t += dt / n
            self._step(dt / n)
            self.camera_step()
        if dt > 0:
            self.vel = ((self.y - y0) / dt, (self.x - x0) / dt, (self.z - z0) / dt)

    # -- camera and other mission commands ------------------------------------ #
    def take_photo(self) -> bool:
        gap = self.params.get("CAM1_INTRVAL_MIN", 0.0)
        if not self.params.get("CAM1_TYPE") or (self.photos and self.t - self.photos[-1][0] < gap):
            return False
        lat, lon = self.ll()
        self.cam_last = (self.t, self.x, self.y)
        self.photos.append((self.t, lat, lon, self.z, self.seq))
        self.send_all(mavlink.MAVLink_camera_feedback_message(
            int(self.t * 1e6), 0, 0, len(self.photos), int(lat * 1e7), int(lon * 1e7), self.z + 580, self.z,
            0, self.gimbal[0], self.heading, 0, 0, len(self.photos)))
        return True

    def camera_step(self):
        if self.cam_time:                       # as ArduPilot: timed photos win over photos by distance
            every, left = self.cam_time
            if (self.cam_last is None or self.t - self.cam_last[0] >= every) and self.take_photo() and left > 0:
                self.cam_time = [every, left - 1] if left > 1 else None
        elif self.cam_dist > 0 and (self.mode == AUTO or not self.params.get("CAM_AUTO_ONLY")):
            if self.cam_last is None:
                self.cam_last = (self.t, self.x, self.y)
            elif math.hypot(self.x - self.cam_last[1], self.y - self.cam_last[2]) >= self.cam_dist:
                self.take_photo()

    def do_command(self, it):
        c, p1, p2, p3 = it.command, it.param1, it.param2, it.param3
        self.done_commands.append((round(self.t, 2), c, p1, p2, p3, it.param4))
        if c == 178:
            if p2 > 0 and p1 in (0, 1):
                self.speed = p2
        elif c == 203 and it.x == 1:
            self.take_photo()
        elif c == 206:
            self.cam_dist = p1
            self.cam_last = None if p1 <= 0 else (self.t, self.x, self.y)
            if p3 == 1:
                self.take_photo()
        elif c == 2000:
            if p3 == 1 or (p3 == 0 and p2 == 0):
                self.take_photo()
            else:
                self.cam_time = [p2, int(p3) or -1]
        elif c == 2001:
            self.cam_time = None
        elif c in (2500, 2501):
            self.video = c == 2500
        elif c == 183:
            self.servos[int(p1)] = int(p2)
        elif c == 181:
            self.relays[int(p1)] = int(p2)
        elif c in (1000, 205):
            self.gimbal = (p1, p2 if c == 1000 else p3)
        elif c in (195, 201):
            self.look = self.xy(it.x / 1e7, it.y / 1e7) if it.x or it.y else None
        elif c == 197:
            self.look = None
        elif c == 115:
            self.yaw_to = self.heading = (self.heading + (p1 if p3 >= 0 else -p1) if it.param4 else p1) % 360

    @staticmethod
    def as_stored(m):
        """The item as ArduPilot keeps it, which is what it sends back."""
        f, c, *v = cmds.stored((m.frame, m.command, m.param1, m.param2, m.param3, m.param4, m.x, m.y, m.z))
        return SimpleNamespace(seq=m.seq, frame=f, command=c, autocontinue=1, param1=float(v[0]), param2=float(v[1]),
                               param3=float(v[2]), param4=float(v[3]), x=int(v[4]), y=int(v[5]), z=float(v[6]))

    def load(self, seq):
        """Go to item `seq`: the next one that moves the drone becomes current, and the commands before it
        run while flying there."""
        items, self.hold_t, self.yaw_to, self.dos = self.mission[0], 0.0, None, []
        hops = 0
        while seq < len(items) and not cmds.is_nav(items[seq].command):
            it = items[seq]
            if it.command == 177:
                hops += 1
                done = self.jumps.get(seq, 0)
                if (it.param2 < 0 or done < it.param2) and 0 < it.param1 < len(items) and hops < 50:
                    self.jumps[seq] = done + 1
                    seq = int(it.param1)
                    continue
            else:
                self.dos.append(it)
            seq += 1
        self.seq, self.cond = seq, None

    def run_dos(self, dt, target=None):
        """Run waiting commands. A condition holds back the ones after it."""
        while self.dos:
            it = self.dos[0]
            if it.command == 112:
                self.cond = (self.cond or 0.0) + dt
                if self.cond < it.param1:
                    return
                self.cond = None
            elif it.command == 114:
                if target and math.hypot(target[0] - self.x, target[1] - self.y) > it.param1:
                    return
            else:
                self.do_command(it)
            self.dos.pop(0)

    def follow_step(self, dt):
        if self.lead is None or time.monotonic() - self.lead[0] > 3.0:
            return                               # no leader: hold
        _, lx, ly, lz, vn, ve, hdg = self.lead
        age = min(time.monotonic() - self.lead[0], 1.0)
        lx, ly = lx + ve * age, ly + vn * age
        fwd, right = self.params.get("FOLL_OFS_X", 0.0), self.params.get("FOLL_OFS_Y", 0.0)
        h = math.radians(hdg) if self.params.get("FOLL_OFS_TYPE", 0) == 1 else 0.0
        north = fwd * math.cos(h) - right * math.sin(h)
        east = fwd * math.sin(h) + right * math.cos(h)
        self.fly_to(lx + east, ly + north, max(lz - self.params.get("FOLL_OFS_Z", 0.0), 1.0), dt,
                    vmax=self.speed + math.hypot(vn, ve))

    def _step(self, dt):
        if self.armed:
            self.battery = max(0.0, self.battery - 100.0 * dt / self.endurance_s * (1.0 if self.airborne else 0.1))
        if not self.armed:
            self.z = max(0.0, self.z - 3 * dt)
            return
        # failsafes
        if self.airborne and self.battery < self.params["BATT_LOW_PCT"] and self.mode not in (RTL, LAND):
            self.text("Battery failsafe", 2)
            self.set_mode(RTL)
        if self.params.get("FENCE_ENABLE") and self.airborne:
            out = self.fence_breached()
            if out and not self.fence_was_breached and time.monotonic() > self.recovery_until:
                self.fence_was_breached = True
                self.text("Polygon fence breached", 2)
                if self.mode not in (RTL, LAND):
                    self.set_mode(RTL)
            elif not out and self.fence_was_breached:
                self.fence_was_breached = False      # back inside: the next exit is a new breach

        if self.mode == AUTO and self.mission_running:
            self.auto_step(dt)
        elif self.mode == RTL:
            self.rtl_step(dt)
        elif self.mode == LAND:
            self.land_step(dt)
        elif self.mode == FOLLOW:
            self.follow_step(dt)
        elif self.target is not None:
            if self.mode == GUIDED and self.ff is not None:
                # position + velocity target: the target moves with the feed-forward until the next one
                if time.monotonic() - getattr(self, "target_time", 0) < 3.0:
                    tx, ty, tz = self.target
                    self.target = (tx + self.ff[1] * dt, ty + self.ff[0] * dt, tz + self.ff[2] * dt)
                else:
                    self.ff = None
                self.fly_to(*self.target, dt, vmax=self.speed + math.hypot(*self.ff[:2]) if self.ff else None)
            else:
                self.fly_to(*self.target, dt)

    def auto_step(self, dt):
        items = self.mission[0]
        if self.auto_paused:
            return
        if self.seq == 0:
            self.load(1)
        if self.seq >= len(items):
            self.run_dos(dt)
            self.mission_running = False
            return
        it = items[self.seq]
        c = it.command
        tx, ty = self.xy(it.x / 1e7, it.y / 1e7) if cmds.located(c) and (it.x or it.y or c in (16, 82)) else (self.x, self.y)
        self.run_dos(dt, (tx, ty))
        if c == 22:
            self.takeoff_alt = it.z
            if self.fly_to(self.x, self.y, it.z, dt):
                self.takeoff_alt = None
                self.advance()
        elif c in (16, 82, 19):                         # waypoint or timed hold: wait here for param1 seconds
            if self.fly_to(tx, ty, it.z, dt):
                self.hold_t = self.hold_t + dt
                if self.hold_t >= getattr(it, "param1", 0):
                    self.advance()
        elif c == 17:                                   # hold until told
            self.fly_to(tx, ty, it.z, dt)
        elif c in (31, 94):
            if self.fly_to(tx, ty, it.z, dt):
                self.advance()
        elif c == 18:                                   # circles, starting north of the centre
            r = abs(it.param3)
            a = self.hold_t * self.speed / max(r, 1.0)
            if self.fly_to(tx + r * math.sin(a), ty + r * math.cos(a), it.z, dt) or self.hold_t:
                self.hold_t += dt
                if a >= 2 * math.pi * it.param1:
                    self.advance()
        elif c == 21:
            if math.hypot(tx - self.x, ty - self.y) > 1.5:
                self.fly_to(tx, ty, self.z, dt)
            else:
                self.land_step(dt)
        elif c == 93:                                   # hover
            self.hold_t += dt
            if self.hold_t >= it.param1:
                self.advance()
        elif c == 20:
            self.set_mode(RTL)
        else:
            self.advance()

    def advance(self):
        self.send_all(mavlink.MAVLink_mission_item_reached_message(self.seq))
        if self.dos and self.dos[0].command not in (112, 114):
            self.run_dos(0.0)
        self.load(self.seq + 1)

    def rtl_step(self, dt):
        rtl_alt = self.params["RTL_ALT"] / 100
        if self.rtl_phase == "climb":
            if self.fly_to(self.x, self.y, max(self.z, rtl_alt), dt):
                self.rtl_phase = "return"
        elif self.rtl_phase == "return":
            if self.fly_to(0, 0, self.z, dt):
                self.rtl_phase = "land"
        else:
            self.land_step(dt)

    def fence_breached(self, lat=None, lon=None):
        """Is the drone (or the point lat/lon) outside its inclusion fence or inside an exclusion?"""
        if not self.mission[1]:
            return False
        if lat is None:
            lat, lon = self.ll()
        return self._outside(Point(lon, lat))

    def _outside(self, p):
        items = self.mission[1]
        incl = [(i.y / 1e7, i.x / 1e7) for i in items if i.command == 5001]
        if len(incl) >= 3 and not Polygon(incl).contains(p):
            return True
        excl, groups = [], []
        for i in items:
            if i.command == 5002:
                excl.append((i.y / 1e7, i.x / 1e7))
                if len(excl) == int(i.param1):
                    groups.append(excl)
                    excl = []
        return any(Polygon(g).contains(p) for g in groups if len(g) >= 3)


async def run(count, gcs_addrs, lat, lon, speedup, spacing=5.0, start_sysid=1, seed=1, ctrl=None, homes=None):
    """Run a fake fleet until cancelled. `ctrl` (a dict) can change "speedup" while running."""
    random.seed(seed)
    ctrl = ctrl if ctrl is not None else {}
    ctrl.setdefault("speedup", speedup)
    copters = []
    try:
        for i in range(count):
            if homes:
                hlat, hlon = homes[i]
            else:
                north = -(i // 10) * spacing
                east = (i % 10) * spacing
                hlat = lat + math.degrees(north / EARTH_R)
                hlon = lon + math.degrees(east / (EARTH_R * math.cos(math.radians(lat))))
            c = FakeCopter(start_sysid + i, (hlat, hlon), gcs_addrs, ctrl["speedup"])
            for l in c.links:
                await l.open()
            copters.append(c)
        ctrl["copters"] = {c.sysid: c for c in copters}
        routes = ctrl.setdefault("routes", {})
        dt_real = 0.05
        last = time.monotonic()
        while True:
            await asyncio.sleep(dt_real)
            now = time.monotonic()
            dt = (now - last) * ctrl["speedup"]
            last = now
            for key, route in list(routes.items()):
                route.tick()
                if route.status.get("finished"):
                    del routes[key]
            for c in copters:
                c.step(dt)
                c.stream(now)
    finally:
        ctrl.pop("copters", None)
        for route in ctrl.pop("routes", {}).values():
            route.stop()
        for c in copters:
            for l in c.links:
                if l.transport:
                    l.transport.close()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--count", type=int, default=5)
    ap.add_argument("--gcs", default="127.0.0.1:14550", help="GCS address for link 1")
    ap.add_argument("--dual", action="store_true", help="also send on a second link (GCS port + 1)")
    ap.add_argument("--lat", type=float, default=-35.3632)
    ap.add_argument("--lon", type=float, default=149.1652)
    ap.add_argument("--speedup", type=float, default=1.0)
    ap.add_argument("--start-sysid", type=int, default=1)
    a = ap.parse_args()
    host, port = a.gcs.split(":")
    addrs = [(host, int(port))] + ([(host, int(port) + 1)] if a.dual else [])
    print(f"{a.count} fake copters -> {addrs}, speedup x{a.speedup}")
    try:
        asyncio.run(run(a.count, addrs, a.lat, a.lon, a.speedup, start_sysid=a.start_sysid))
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
