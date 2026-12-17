"""Pre-flight check of each drone's failsafe settings (ArduCopter parameters).

swarmctl flies drones in GUIDED and AUTO from the laptop, with a safety pilot on an RC transmitter.
These settings decide what a drone does by itself when one of those links or its battery fails.
swarmctl never changes them: it reads them when a drone connects and flags missing or risky ones.
Levels: "ok", "check" (works, but think about it), "bad" (unsafe for this way of flying).
"""
from __future__ import annotations

import time

PARAMS = ["FS_THR_ENABLE", "FS_GCS_ENABLE", "BATT_FS_LOW_ACT", "BATT_FS_CRT_ACT",
          "BATT_LOW_VOLT", "BATT_CRT_VOLT", "BATT_LOW_MAH", "BATT_CRT_MAH", "THR_DZ",
          "FENCE_ENABLE", "FENCE_TYPE", "FENCE_ACTION", "FENCE_ALT_MAX", "FENCE_RADIUS"]

# FS_THR_ENABLE (RC transmitter lost)
RC_ACTIONS = {0: "nothing", 1: "RTL", 2: "continue the mission in AUTO, otherwise RTL", 3: "land",
              4: "SmartRTL, otherwise RTL", 5: "SmartRTL, otherwise land", 6: "land sequence, otherwise RTL",
              7: "brake, otherwise land"}
# FS_GCS_ENABLE (laptop / telemetry link lost)
GCS_ACTIONS = {0: "nothing", 1: "RTL", 2: "continue the mission in AUTO, otherwise RTL", 3: "SmartRTL, otherwise RTL",
               4: "SmartRTL, otherwise land", 5: "land", 6: "land sequence, otherwise RTL", 7: "brake, otherwise land"}
# BATT_FS_LOW_ACT / BATT_FS_CRT_ACT
BATT_ACTIONS = {0: "nothing", 1: "land", 2: "RTL", 3: "SmartRTL, otherwise RTL", 4: "SmartRTL, otherwise land",
                5: "TERMINATE (motors stop, the drone falls)", 6: "land sequence, otherwise RTL",
                7: "brake, otherwise land"}


# FENCE_ACTION (the drone's own geofence: swarmctl never writes or changes it)
FENCE_ACTIONS = {0: "report only (no action)", 1: "RTL, otherwise land", 2: "land", 3: "SmartRTL, otherwise RTL",
                 4: "brake, otherwise land", 5: "SmartRTL, otherwise land"}


def _fence_kinds(p) -> str:
    t = int(p.get("FENCE_TYPE") or 0)
    kinds = []
    if t & 1:
        kinds.append(f"max altitude {p['FENCE_ALT_MAX']:g} m" if p.get("FENCE_ALT_MAX") is not None else "max altitude")
    if t & 2:
        kinds.append(f"circle {p['FENCE_RADIUS']:g} m round home" if p.get("FENCE_RADIUS") is not None else "circle")
    if t & 4:
        kinds.append("polygon (as loaded on the drone)")
    if t & 8:
        kinds.append("min altitude")
    return ", ".join(kinds) or "no fence type selected"


def _act(table, value):
    return table.get(int(value), f"action {int(value)}")


def assess(p: dict, cells: int | None = None) -> list[dict]:
    """Grade the settings. `p` maps parameter name -> value (None = the drone didn't answer)."""
    out = []

    def add(name, level, text):
        out.append({"param": name, "value": p.get(name), "level": level, "text": text})

    v = p.get("FS_THR_ENABLE")
    if v is None:
        add("FS_THR_ENABLE", "check", "RC loss failsafe: no reply from the drone")
    elif int(v) == 0:
        add("FS_THR_ENABLE", "bad", "RC loss failsafe is OFF: losing the transmitter does nothing")
    else:
        add("FS_THR_ENABLE", "ok", f"RC transmitter lost: {_act(RC_ACTIONS, v)}")

    v = p.get("FS_GCS_ENABLE")
    if v is None:
        add("FS_GCS_ENABLE", "check", "Telemetry loss failsafe: no reply from the drone")
    elif int(v) == 0:
        add("FS_GCS_ENABLE", "check", "Telemetry link lost: nothing. A drone in GUIDED keeps hovering "
                                     "until its battery failsafe (1 = RTL is common for swarm flying)")
    else:
        add("FS_GCS_ENABLE", "ok", f"Telemetry link lost: {_act(GCS_ACTIONS, v)}")

    for kind, act, volt, mah, missing_level in (("low", "BATT_FS_LOW_ACT", "BATT_LOW_VOLT", "BATT_LOW_MAH", "check"),
                                                ("critical", "BATT_FS_CRT_ACT", "BATT_CRT_VOLT", "BATT_CRT_MAH", "check")):
        a, vv, mm = p.get(act), p.get(volt), p.get(mah)
        if a is None:
            add(act, "check", f"Battery {kind} failsafe: no reply from the drone")
            continue
        if int(a) == 5:
            add(act, "bad", f"Battery {kind}: TERMINATE. The motors stop and the drone falls")
            continue
        if int(a) == 0:
            add(act, missing_level, f"Battery {kind} failsafe action is none")
            continue
        if not vv and not mm:
            add(act, missing_level, f"Battery {kind}: action is {_act(BATT_ACTIONS, a)}, but {volt} and {mah} "
                                    "are 0, so it never triggers")
            continue
        level = f"{vv:.2f} V" if vv else f"{mm:.0f} mAh used"
        if vv and cells:
            level += f" ({vv / cells:.2f} V/cell)"
        add(act, "ok", f"Battery {kind} at {level}: {_act(BATT_ACTIONS, a)}")

    batt = [i for i in out if i["param"] in ("BATT_FS_LOW_ACT", "BATT_FS_CRT_ACT")]
    if all(i["level"] == "check" and "no reply" not in i["text"] for i in batt):
        for i in batt:
            i["level"] = "bad"
            i["text"] += ". No battery failsafe is set at all"

    v = p.get("THR_DZ")
    if v is None:
        add("THR_DZ", "check", "Throttle mid-stick band: no reply from the drone")
    elif v < 30:
        add("THR_DZ", "check", f"Throttle mid-stick band is narrow ({v:g}): hard to hold altitude when a pilot takes over")
    else:
        add("THR_DZ", "ok", f"Throttle mid-stick band {v:g}: center the throttle before taking over in LOITER")

    v = p.get("FENCE_ENABLE")
    if v is None:
        add("FENCE_ENABLE", "check", "Drone geofence: no reply from the drone")
    elif int(v) == 0:
        add("FENCE_ENABLE", "check", "Drone geofence is off (swarmctl doesn't set one: use Mission Planner)")
    else:
        a = p.get("FENCE_ACTION")
        on_breach = _act(FENCE_ACTIONS, a) if a is not None else "unknown action"
        add("FENCE_ENABLE", "check" if a is not None and int(a) == 0 else "ok",
            f"Drone geofence on: {_fence_kinds(p)}. On breach: {on_breach}")
    return out


def summary(items: list[dict]) -> dict:
    bad = [i for i in items if i["level"] == "bad"]
    check = [i for i in items if i["level"] == "check"]
    return {"bad": len(bad), "check": len(check)}


async def read(core, v) -> dict:
    """Read the parameters from one drone and store the result on it (v.failsafes)."""
    v.failsafes = dict(v.failsafes or {}, reading=True)
    values = {}
    for name in PARAMS:
        if not v.connected:
            break
        values[name] = await core.param_get(v.sysid, name, retries=2)
    items = assess(values, v.cells)
    v.failsafes = {"items": items, "time": time.time(), "reading": False, **summary(items)}
    s = v.failsafes
    if s["bad"] or s["check"]:
        core.event("warn" if s["bad"] else "info",
                   "Failsafe settings: " + "; ".join(i["text"] for i in items if i["level"] != "ok"), v.sysid)
    return v.failsafes
