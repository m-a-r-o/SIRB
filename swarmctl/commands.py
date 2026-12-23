"""The mission commands ArduCopter supports: numbers, parameters, limits, and what ArduPilot keeps.

Sources:
  * numbers and meanings: ArduPilot's "Copter Mission Command List" and "MAVLink Mission Command
    Messages (MAV_CMD)" wiki pages;
  * what is stored: AP_Mission::mavlink_int_to_mission_cmd / mission_cmd_to_mavlink_int in the
    ArduPilot source (checked against Copter 4.6.3).

ArduPilot packs each command into 15 bytes. Many fields become whole numbers or are dropped, so a value
it can't keep comes back different. `check()` refuses such a value before it is sent, and `stored()` says
exactly what a correct read-back looks like, so every value and the frame can be compared.
"""
from __future__ import annotations

import math
import struct
from dataclasses import dataclass, field

FIELDS = ("p1", "p2", "p3", "p4", "x", "y", "z")
RANGES = {"u8": (0, 255), "i8": (-128, 127), "u16": (0, 65535), "i16": (-32768, 32767)}
# altitude frames ArduPilot accepts for commands with a position -> the frame it reads back
FRAMES = {0: 0, 5: 0, 2: 0, 3: 3, 6: 3, 10: 10, 11: 10}
MAX_ALT_M = 83000          # LOCATION_ALT_MAX_M


@dataclass
class F:
    """One field of a command. kind: f (float), u8/i8/u16/i16 (whole numbers ArduPilot packs small)."""
    key: str
    label: str
    kind: str = "f"
    default: float = 0
    unit: str = ""
    min: float | None = None
    max: float | None = None
    help: str = ""
    options: dict | None = None      # value -> name

    def describe(self) -> dict:
        lo, hi = RANGES.get(self.kind, (None, None))
        return {"key": self.key, "label": self.label, "whole": self.kind != "f", "default": self.default,
                "unit": self.unit, "min": self.min if self.min is not None else lo,
                "max": self.max if self.max is not None else hi, "help": self.help,
                "options": [[k, v] for k, v in self.options.items()] if self.options else None}


@dataclass
class Command:
    id: int
    name: str                        # MAV_CMD name without the prefix
    label: str
    group: str
    fields: list[F] = field(default_factory=list)
    located: bool = False            # has a latitude, longitude and height
    help: str = ""
    needs: str = ""                  # camera | video | gimbal | servo | relay: checked before launch

    @property
    def nav(self) -> bool:
        return is_nav(self.id)

    def describe(self) -> dict:
        return {"id": self.id, "name": self.name, "label": self.label, "group": self.group, "located": self.located,
                "help": self.help, "nav": self.nav, "fields": [f.describe() for f in self.fields]}


ONOFF = {1: "On", 0: "Off"}
CAM = F("p1", "Camera", "u8", 0, help="0 = every camera, 1 = first, 2 = second")
TURN = {0: "Shortest way", 1: "Clockwise", -1: "Anticlockwise"}

_ALL = [
    # ---- movement
    Command(16, "NAV_WAYPOINT", "Waypoint", "Fly", [F("p1", "Wait", "u16", 0, "s")], True, "Fly to a point."),
    Command(82, "NAV_SPLINE_WAYPOINT", "Spline waypoint", "Fly", [F("p1", "Wait", "u16", 0, "s")], True,
            "Fly to a point along a smooth curve."),
    Command(17, "NAV_LOITER_UNLIM", "Hold until told", "Fly", [], True, "Hold at a point until the mode is changed."),
    Command(18, "NAV_LOITER_TURNS", "Circle", "Fly",
            [F("p1", "Turns", "f", 1, min=0, max=255), F("p3", "Radius", "f", 10, "m", -2550, 2550,
                                                       "Negative = anticlockwise. Whole metres; tens of metres above 255")],
            True, "Fly circles round a point."),
    Command(19, "NAV_LOITER_TIME", "Hold for a time", "Fly", [F("p1", "Time", "u16", 10, "s")], True),
    Command(31, "NAV_LOITER_TO_ALT", "Climb or descend at a point", "Fly", [], True,
            "Go to a point and change to its height before continuing."),
    Command(20, "NAV_RETURN_TO_LAUNCH", "Return to launch", "Fly", [], False, "Fly home and land. The mission ends."),
    Command(21, "NAV_LAND", "Land", "Fly", [], True, "Land at the point. The mission ends."),
    Command(22, "NAV_TAKEOFF", "Take off", "Fly", [], True, "Climb straight up to the height."),
    Command(94, "NAV_PAYLOAD_PLACE", "Place payload", "Fly", [F("p1", "Lowest descent", "f", 10, "m", 0, 655)], True,
            "Descend until the payload touches down, release it and climb back."),
    Command(92, "NAV_GUIDED_ENABLE", "Hand over to a computer", "Fly", [F("p1", "Hand over", "u16", 1, options=ONOFF)], False,
            "Lets an onboard computer steer. Set limits first with Guided limits."),
    Command(42703, "NAV_ATTITUDE_TIME", "Hold an attitude", "Fly",
            [F("p1", "Time", "u16", 1, "s"), F("p2", "Roll", "i16", 0, "°", -180, 180), F("p3", "Pitch", "i8", 0, "°", -90, 90),
             F("p4", "Yaw", "i16", 0, "°", -180, 360), F("x", "Climb rate", "i16", 0, "m/s")],
            help="Holds a lean angle without position control. For experts."),
    Command(42702, "NAV_SCRIPT_TIME", "Run a script step", "Fly",
            [F("p1", "Command", "u8"), F("p2", "Timeout", "u8", 10, "s"), F("p3", "Argument 1"), F("p4", "Argument 2"),
             F("x", "Argument 3", "i16"), F("y", "Argument 4", "i16")], help="Needs SCR_ENABLE = 1 and a Lua script."),
    # ---- waiting
    Command(93, "NAV_DELAY", "Wait", "Wait",
            [F("p1", "Seconds", "f", 5, "s", -1, 86400, "-1 = wait for the clock time instead"),
             F("p2", "Until hour (UTC)", "i8", 0, min=-1, max=23), F("p3", "Until minute", "i8", 0, min=-1, max=59),
             F("p4", "Until second", "i8", 0, min=-1, max=59)], help="Stop and hover before going on."),
    Command(112, "CONDITION_DELAY", "Delay the next command", "Wait", [F("p1", "Seconds", "f", 5, "s", 0)],
            help="Holds back the next command, not the flight. Skipped if the next waypoint is reached first."),
    Command(114, "CONDITION_DISTANCE", "Wait until near the next waypoint", "Wait", [F("p1", "Distance", "f", 10, "m", 0)],
            help="Holds back the next command until the drone is this close to the next waypoint."),
    # ---- camera
    Command(203, "DO_DIGICAM_CONTROL", "Take photo", "Camera",
            [F("p1", "Session", "u8"), F("p2", "Zoom position", "u8"), F("p3", "Zoom step", "i8"),
             F("p4", "Focus lock", "u8"), F("x", "Shoot", "u8", 1, options=ONOFF), F("y", "Command ID", "u8")],
            needs="camera"),
    Command(206, "DO_SET_CAM_TRIGG_DIST", "Photos by distance", "Camera",
            [F("p1", "Every", "f", 20, "m", 0, help="0 stops them"), F("p3", "First photo now", "u8", 1, options=ONOFF)],
            needs="camera"),
    Command(2000, "IMAGE_START_CAPTURE", "Photos by time", "Camera",
            [CAM, F("p2", "Every", "f", 2, "s", 0), F("p3", "How many", "u16", 0, help="0 = until stopped"),
             F("p4", "Sequence number", "u16", 0)], needs="camera"),
    Command(2001, "IMAGE_STOP_CAPTURE", "Stop timed photos", "Camera", [CAM], needs="camera"),
    Command(2500, "VIDEO_START_CAPTURE", "Start video", "Camera", [F("p1", "Stream", "u8", 0, help="0 = all")], needs="video"),
    Command(2501, "VIDEO_STOP_CAPTURE", "Stop video", "Camera", [F("p1", "Stream", "u8", 0, help="0 = all")], needs="video"),
    Command(531, "SET_CAMERA_ZOOM", "Zoom", "Camera",
            [F("p1", "Type", "u8", 2, options={1: "Rate", 2: "Percent"}), F("p2", "Value", "f", 0)], needs="video"),
    Command(532, "SET_CAMERA_FOCUS", "Focus", "Camera",
            [F("p1", "Type", "u8", 4, options={1: "Rate", 2: "Percent", 4: "Auto", 5: "Auto, once", 6: "Auto, continuous"}),
             F("p2", "Value", "f", 0)], needs="video"),
    Command(534, "SET_CAMERA_SOURCE", "Camera lens", "Camera",
            [CAM, F("p2", "Main lens", "u8", 0, options={0: "Default", 1: "RGB", 2: "Infrared", 3: "Near infrared"}),
             F("p3", "Second lens", "u8", 0, options={0: "Default", 1: "RGB", 2: "Infrared", 3: "Near infrared"})], needs="video"),
    Command(202, "DO_DIGICAM_CONFIGURE", "Camera settings", "Camera",
            [F("p1", "Mode", "u8"), F("p2", "Shutter 1/s", "u16"), F("p3", "Aperture", "u8"), F("p4", "ISO", "u16"),
             F("x", "Exposure type", "u8"), F("y", "Command ID", "u8"), F("z", "Engine cut-off", "f", 0, "s")], needs="camera"),
    # ---- gimbal and pointing
    Command(1000, "DO_GIMBAL_MANAGER_PITCHYAW", "Gimbal angle", "Point",
            [F("p1", "Pitch", "i8", -90, "°", -90, 90, "-90 = straight down, 0 = level"), F("p2", "Yaw", "i16", 0, "°", -360, 360),
             F("p3", "Pitch rate", "i8", 0, "°/s"), F("p4", "Yaw rate", "i8", 0, "°/s"),
             F("x", "Yaw from", "u8", 0, options={0: "Drone's nose", 16: "North"}),
             F("z", "Gimbal", "u8", 0, help="0 = main gimbal")], needs="gimbal"),
    Command(205, "DO_MOUNT_CONTROL", "Gimbal angle (older)", "Point",
            [F("p1", "Pitch", "f", -90, "°"), F("p2", "Roll", "f", 0, "°"), F("p3", "Yaw", "f", 0, "°")], needs="gimbal"),
    Command(115, "CONDITION_YAW", "Turn the drone", "Point",
            [F("p1", "Heading", "f", 0, "°", 0, 360), F("p2", "Turn rate", "f", 0, "°/s", 0, help="0 = normal rate"),
             F("p3", "Direction", "i8", 0, options=TURN), F("p4", "Measured from", "u8", 0, options={0: "North", 1: "Current heading"})],
            help="Lasts until the next waypoint."),
    Command(195, "DO_SET_ROI_LOCATION", "Look at a point", "Point", [F("p1", "Gimbal", "u16", 0)], True,
            "Keeps the gimbal, or the drone's nose without one, pointed at a place."),
    Command(197, "DO_SET_ROI_NONE", "Stop looking", "Point", [F("p1", "Gimbal", "u16", 0)]),
    Command(201, "DO_SET_ROI", "Look at a point (older)", "Point", [F("p1", "Type", "u16", 0)], True),
    # ---- speed and outputs
    Command(178, "DO_CHANGE_SPEED", "Speed", "Speed",
            [F("p1", "Which", "u8", 1, options={1: "Horizontal", 2: "Climb", 3: "Descent"}), F("p2", "Speed", "f", 5, "m/s", 0),
             F("p3", "Throttle", "f", 0, "%", -1, 100)]),
    Command(183, "DO_SET_SERVO", "Servo", "Outputs",
            [F("p1", "Output", "u8", 9, min=1, max=32), F("p2", "PWM", "u16", 1500, "µs", 0, 2200)], needs="servo"),
    Command(184, "DO_REPEAT_SERVO", "Move a servo several times", "Outputs",
            [F("p1", "Output", "u8", 9, min=1, max=32), F("p2", "PWM", "u16", 1500, "µs", 0, 2200), F("p3", "Times", "i16", 1),
             F("p4", "Cycle", "f", 1, "s", 0)], needs="servo"),
    Command(181, "DO_SET_RELAY", "Relay", "Outputs",
            [F("p1", "Relay", "u8", 0, max=15, help="0 = the first relay"), F("p2", "Switch", "u8", 1, options=ONOFF)], needs="relay"),
    Command(182, "DO_REPEAT_RELAY", "Switch a relay several times", "Outputs",
            [F("p1", "Relay", "u8", 0, max=15), F("p2", "Times", "i16", 1), F("p3", "Cycle", "f", 1, "s", 0)], needs="relay"),
    Command(211, "DO_GRIPPER", "Gripper", "Outputs",
            [F("p1", "Gripper", "u8", 1), F("p2", "Action", "u8", 0, options={0: "Release", 1: "Grab"})]),
    Command(42600, "DO_WINCH", "Winch", "Outputs",
            [F("p1", "Winch", "u8", 1), F("p2", "Action", "u8", 1, options={0: "Relax", 1: "Length", 2: "Speed"}),
             F("p3", "Length", "f", 0, "m"), F("p4", "Speed", "f", 0, "m/s")]),
    Command(216, "DO_SPRAYER", "Sprayer", "Outputs", [F("p1", "Sprayer", "u16", 1, options=ONOFF)]),
    Command(218, "DO_AUX_FUNCTION", "Auxiliary function", "Outputs",
            [F("p1", "Function", "u16", 0, help="The same number as RCx_OPTION"),
             F("p2", "Switch", "u8", 2, options={0: "Low", 1: "Middle", 2: "High"})]),
    Command(217, "DO_SEND_SCRIPT_MESSAGE", "Message to a script", "Outputs",
            [F("p1", "ID", "u16"), F("p2", "Value 1"), F("p3", "Value 2"), F("p4", "Value 3")]),
    # ---- mission flow
    Command(177, "DO_JUMP", "Repeat from a point", "Flow",
            [F("p1", "Point", "u16", 1, min=1, help="The number of the point or line to go back to"),
             F("p2", "Times", "i16", 1, min=-1, help="-1 = for ever")]),
    Command(600, "JUMP_TAG", "Tag", "Flow", [F("p1", "Tag", "u16", 1)], help="A place Jump to tag can go to."),
    Command(601, "DO_JUMP_TAG", "Jump to tag", "Flow", [F("p1", "Tag", "u16", 1), F("p2", "Times", "i16", 1, min=-1)]),
    Command(215, "DO_SET_RESUME_REPEAT_DIST", "Rewind on resume", "Flow", [F("p1", "Distance", "u16", 0, "m")],
            help="Needs ArduPilot's own rewind-on-resume feature."),
    Command(188, "DO_RETURN_PATH_START", "Return path starts here", "Flow", [], True),
    Command(189, "DO_LAND_START", "Landing sequence starts here", "Flow", [], True),
    # ---- safety and set-up
    Command(179, "DO_SET_HOME", "Move home", "Safety", [F("p1", "Use", "u16", 1, options={1: "Where it is now", 0: "This point"})], True,
            "Return to launch goes to the new home."),
    Command(207, "DO_FENCE_ENABLE", "Fence", "Safety", [F("p1", "Fence", "u16", 1, options={1: "On", 0: "Off", 2: "Floor off"})]),
    Command(208, "DO_PARACHUTE", "Parachute", "Safety", [F("p1", "Action", "u16", 1, options={0: "Disable", 1: "Enable", 2: "Release now"})]),
    Command(222, "DO_GUIDED_LIMITS", "Guided limits", "Safety",
            [F("p1", "Time", "u16", 0, "s"), F("p2", "Lowest", "f", 0, "m"), F("p3", "Highest", "f", 0, "m"),
             F("p4", "Distance", "f", 0, "m")]),
]
CATALOGUE: dict[int, Command] = {c.id: c for c in _ALL}

# The simple buttons. Each adds one or more commands with these values; `ask` are the fields shown.
QUICK = [
    {"key": "photo", "label": "Photo", "tip": "Take one photo here.", "add": [{"command": 203, "x": 1}], "ask": []},
    {"key": "photo_dist", "label": "Photos by distance", "tip": "A photo now, then one every so many metres.",
     "add": [{"command": 206, "p1": 20, "p3": 1}], "ask": ["p1"]},
    {"key": "photo_time", "label": "Photos by time", "tip": "A photo now, then one every so many seconds.",
     "add": [{"command": 2000, "p2": 2}], "ask": ["p2"]},
    {"key": "photo_stop", "label": "Stop photos", "tip": "Stops photos by distance and by time.",
     "add": [{"command": 206, "p1": 0}, {"command": 2001}], "ask": []},
    {"key": "video", "label": "Video on", "tip": "Start recording. Needs a gimbal or MAVLink camera.", "add": [{"command": 2500}], "ask": []},
    {"key": "video_stop", "label": "Video off", "tip": "Stop recording.", "add": [{"command": 2501}], "ask": []},
    {"key": "gimbal", "label": "Gimbal", "tip": "Point the camera. -90 is straight down.", "add": [{"command": 1000, "p1": -90}], "ask": ["p1", "p2"]},
    {"key": "yaw", "label": "Turn", "tip": "Turn the drone to a heading. It lasts until the next waypoint.",
     "add": [{"command": 115}], "ask": ["p1", "p3", "p4"]},
    {"key": "roi", "label": "Look at", "tip": "Keep looking at a place you pick on the map.", "add": [{"command": 195}], "ask": ["place"]},
    {"key": "wait", "label": "Wait", "tip": "Stop and hover.", "add": [{"command": 93, "p1": 5}], "ask": ["p1"]},
    {"key": "speed", "label": "Speed", "tip": "Change the flying speed from here on.", "add": [{"command": 178, "p1": 1, "p2": 5}], "ask": ["p2"]},
    {"key": "servo", "label": "Servo", "tip": "Move a servo output.", "add": [{"command": 183, "p1": 9, "p2": 1500}], "ask": ["p1", "p2"]},
    {"key": "relay", "label": "Relay", "tip": "Switch a relay.", "add": [{"command": 181, "p1": 0, "p2": 1}], "ask": ["p1", "p2"]},
]


def describe() -> dict:
    return {"commands": [c.describe() for c in _ALL], "quick": QUICK}


def is_nav(cid: int) -> bool:
    """Commands that move or hold the drone; ArduPilot runs them one after another."""
    return cid <= 95 or cid in (42702, 42703, 213)


def located(cid: int) -> bool:
    c = CATALOGUE.get(cid)
    return c.located if c else False


def f32(x: float) -> float:
    return struct.unpack("<f", struct.pack("<f", float(x)))[0]


def _f16(x: float) -> float:
    return struct.unpack("<e", struct.pack("<e", float(x)))[0]


def label(cid: int) -> str:
    return CATALOGUE[cid].label if cid in CATALOGUE else f"Command {cid}"


def check(command: int, frame: int, values: dict) -> list[str]:
    """Why ArduPilot would refuse, change or ignore these values (empty = it keeps every one).
    `values` has p1..p4, x, y, z; for a command with a position x and y are degrees and z is metres."""
    c = CATALOGUE.get(command)
    out = []
    if not isinstance(command, int) or not 0 < command <= 65535:
        return ["The command number must be 1 to 65535"]
    v = {k: values.get(k) or 0 for k in FIELDS}
    for k, x in v.items():
        if not isinstance(x, (int, float)) or not math.isfinite(x):
            return [f"{label(command)}: {k} is not a number"]
    if c is None:
        return []                       # a raw command: ArduPilot itself says yes or no, and the read-back compares it
    known = {f.key: f for f in c.fields}
    for k, x in v.items():
        f = known.get(k)
        if f is None:
            if c.located and k in ("x", "y", "z"):
                continue
            if x:
                out.append(f"{c.label}: ArduPilot ignores {k}, leave it at 0")
            continue
        lo, hi = f.describe()["min"], f.describe()["max"]
        if f.kind != "f" and x != int(x):
            out.append(f"{c.label}: {f.label} must be a whole number, ArduPilot drops the rest")
        elif (lo is not None and x < lo) or (hi is not None and x > hi):
            out.append(f"{c.label}: {f.label} must be {lo if lo is not None else 'any'} to {hi if hi is not None else 'any'}")
    if command == 18 and not out:
        turns, r = v["p1"], abs(v["p3"])
        if turns > 1 and turns != int(turns):
            out.append(f"{c.label}: turns above 1 must be whole")
        if r != int(r) or (r > 255 and r % 10):
            out.append(f"{c.label}: ArduPilot keeps the radius in whole metres, and in tens of metres above 255")
    if c.located:
        if abs(v["x"]) > 90 or abs(v["y"]) > 180:
            out.append(f"{c.label}: the position is not on the map")
        if abs(v["z"]) >= MAX_ALT_M:
            out.append(f"{c.label}: the height is out of range")
        if frame not in FRAMES:
            out.append(f"{c.label}: ArduPilot does not support altitude frame {frame}")
    return out


def stored(t: tuple) -> tuple:
    """The mission item a drone running ArduCopter reads back after being sent `t`
    (frame, command, p1, p2, p3, p4, x, y, z), with every conversion ArduPilot makes."""
    frame, cid, p1, p2, p3, p4, x, y, z = t
    c = CATALOGUE.get(cid)
    if c is None:
        return t
    v = dict(zip(FIELDS, (p1, p2, p3, p4, x, y, z)))
    out = dict.fromkeys(FIELDS, 0)
    for f in c.fields:
        out[f.key] = f32(v[f.key]) if f.kind == "f" else int(v[f.key])
    if cid == 17:
        out["p3"] = int(abs(p3)) * (-1 if p3 < 0 else 1)
    elif cid == 18:
        frac = 0 < p1 < 1
        out["p1"] = int(min(255, p1 * 256)) / 256 if frac else int(min(255, p1))
        r = abs(p3)
        out["p3"] = (int(r) if r <= 255 else int(min(255, r * 0.1)) * 10) * (-1 if p3 < 0 else 1)
        out["p4"] = 1 if p4 > 0 else 0
    elif cid == 19:
        out["p3"], out["p4"] = (-1 if p3 < 0 else 1), (1 if p4 > 0 else 0)
    elif cid == 21:
        out["p1"], out["p4"] = int(p1), (-1 if p4 < 0 else 1)
    elif cid == 22:
        out["p1"] = int(p1)
    elif cid == 31:
        out["p2"], out["p4"] = int(abs(p2)) * (-1 if p2 < 0 else 1), (1 if p4 > 0 else 0)
    elif cid == 94:
        out["p1"] = int(f32(f32(p1) * 100)) * 0.01
    elif cid == 205:
        out["z"] = 2                    # always reports MAV_MOUNT_MODE_MAVLINK_TARGETING
    elif cid == 42702:
        out["p3"], out["p4"] = _f16(p3), _f16(p4)
    if c.located:
        out["x"], out["y"], out["z"] = int(x), int(y), int(f32(f32(z) * 100)) * 0.01
        return (FRAMES.get(frame, frame), cid, *(out[k] for k in FIELDS))
    return (0, cid, *(out[k] for k in FIELDS))


def _match(a: tuple, b: tuple) -> str:
    """'' when two items hold the same values, else the first field that differs."""
    if a[1] != b[1]:
        return f"command {b[1]} instead of {a[1]}"
    if a[0] != b[0]:
        return f"frame {b[0]} instead of {a[0]}"
    for k, x, y in zip(FIELDS, a[2:], b[2:]):
        x, y = float(x), float(y)
        if k in ("x", "y"):
            ok = x == y
        elif k == "z":
            ok = abs(x - y) <= 0.011     # ArduPilot stores whole centimetres
        else:
            ok = abs(x - y) <= 1e-5 * max(1.0, abs(x))
        if not ok:
            return f"{k} is {y:g} instead of {x:g}"
    return ""


def difference(sent: tuple, back: tuple) -> str:
    """'' when `back` is a correct read-back of `sent`: exactly what ArduPilot stores, or exactly what was
    sent. Otherwise says which value is wrong."""
    why = _match(stored(sent), back)
    return why and (_match(tuple(sent), back) and why)
