"""Formation flying driven from the ground station: the same method as
Mission Planner's Swarm → Formation, with a few safety improvements.

Every follower gets a slot (right, forward, up metres from the leader). Ten
times a second swarmctl sends each follower a GUIDED target: the leader's
position plus its slot, turned with the leader's heading, with the leader's
velocity as feed-forward so followers don't lag behind.

Differences from Mission Planner:
  * the leader's position is predicted forward by its age, so radio delay
    doesn't make followers trail behind;
  * yaw goes in the same packet as the position (Mission Planner sends a
    separate CONDITION_YAW command up to 10 times a second);
  * the slot can turn with the leader's heading, its direction of travel, or
    stay fixed to north (a leader yawing on the spot no longer swings the
    whole formation round);
  * the leader's speed is capped (default 5 m/s) and followers may fly a
    margin faster, so they can always regain their slot;
  * a minimum altitude, a slot-spacing check, and
    hold/stop when the leader's position is lost or it lands.
"""
from __future__ import annotations

import math

from . import Behavior, Param, register


@register
class Formation(Behavior):
    name = "Formation (ground-driven)"
    description = ("Followers keep their slot around the leader. Fly the leader with its RC transmitter, a mission "
                   "or Fly here. swarmctl steers the followers 10 times a second (Mission Planner's method).")
    rate_hz = 10.0

    leader_speed = Param(float, 5.0, unit="m/s", min=0, max=15, label="Leader speed cap",
                         help="Caps the leader while the formation runs (formations hold best at 2–5 m/s). "
                              "0 = no cap. Restored when stopped.")
    turn_with = Param(str, "leader heading", label="Slots turn with",
                      help="leader heading | direction of travel | north (fixed)")
    yaw = Param(str, "same as leader", label="Follower yaw", help="same as leader | direction of travel")
    feed_forward = Param(bool, True, label="Use leader velocity",
                         help="Send the leader's velocity with each target so followers keep up")
    gain = Param(float, 0.5, unit="1/s", min=0, max=2, label="Slot correction gain",
                 help="Extra velocity per metre of slot error, on top of the leader's velocity. ArduCopter alone "
                      "trails a moving target by about 1.5 s; this closes the gap. 0 = Mission Planner behaviour")
    min_alt = Param(float, 5.0, unit="m", min=2, label="Minimum altitude",
                    help="Followers never go below this, even if the leader descends")
    catch_up = Param(float, 3.0, unit="m/s", min=1, max=10, label="Catch-up margin",
                     help="Followers may fly this much faster than the leader's speed cap to regain their slot")

    def setup(self, swarm):
        self._basis = None
        mode = self.turn_with.lower()
        if not any(k in mode for k in ("leader", "travel", "north")):
            raise ValueError(f"Slots turn with: unknown choice '{self.turn_with}'")

    def _heading(self, L) -> float:
        mode = self.turn_with.lower()
        if "north" in mode:
            return 0.0
        if "travel" in mode:
            if L.speed > 1.0:
                self._basis = math.degrees(math.atan2(L.ve, L.vn)) % 360
            return self._basis if self._basis is not None else L.heading
        return L.heading

    def tick(self, swarm, dt):
        L = swarm.leader_now()
        if L is None:
            return
        h = self._heading(L)
        base_vel = (L.vn, L.ve, L.vd) if self.feed_forward else None
        yaw = L.heading if self.yaw.lower().startswith("same") else None
        for f in swarm.followers:
            lat, lon, alt = swarm.slot(L, swarm.offsets.get(f.sysid, (0.0, 0.0, 0.0)), h)
            alt = max(alt, self.min_alt)
            vel = base_vel
            if vel is not None and self.gain > 0 and f.lat is not None:
                # slot error (north, east, down) -> correction velocity, capped at the catch-up margin
                d = swarm.distance(f.lat, f.lon, lat, lon)
                b = math.radians(swarm.bearing(f.lat, f.lon, lat, lon))
                cn, ce, cd = d * math.cos(b) * self.gain, d * math.sin(b) * self.gain, (f.alt - alt) * self.gain
                mag = math.sqrt(cn * cn + ce * ce + cd * cd)
                cap = self.catch_up
                if mag > cap:
                    cn, ce, cd = cn * cap / mag, ce * cap / mag, cd * cap / mag
                vel = (vel[0] + cn, vel[1] + ce, vel[2] + cd)
            if yaw is None and f.lat is not None and swarm.distance(f.lat, f.lon, lat, lon) > 3:
                fyaw = swarm.bearing(f.lat, f.lon, lat, lon)
            else:
                fyaw = yaw
            swarm.goto(f, lat, lon, alt, vel=vel, yaw=fyaw)
