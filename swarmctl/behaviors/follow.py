"""Leader-follower flown by the autopilots themselves (ArduCopter FOLLOW mode).

swarmctl writes each follower's FOLL_* parameters (leader's system ID and its
slot) and switches it to FOLLOW. The follower then steers itself from the
leader's position reports. With one radio per drone the followers can't hear
the leader, so swarmctl relays the leader's position packets to them.

Compared with the ground-driven formation, this keeps working smoothly if the
laptop is slow, and the control loop runs on the drone. It still needs the
relay, so the laptop and links must stay up.
"""
from __future__ import annotations

from . import Behavior, Param, register
from ..vehicle import FOLLOW


@register
class OnboardFollow(Behavior):
    name = "Follow (onboard FOLLOW mode)"
    description = ("Each follower flies ArduPilot's FOLLOW mode with its slot in FOLL_OFS_*. swarmctl relays the "
                   "leader's position to the followers over their own links.")
    rate_hz = 2.0
    follower_mode = FOLLOW

    leader_speed = Param(float, 5.0, unit="m/s", min=0, max=15, label="Leader speed cap",
                         help="Caps the leader while the formation runs (formations hold best at 2–5 m/s). "
                              "0 = no cap. Restored when stopped.")
    turn_with = Param(str, "leader heading", label="Slots turn with", help="leader heading | north (fixed)")
    yaw = Param(str, "same as leader", label="Follower yaw",
                help="same as leader | face leader | direction of travel | none")
    max_distance = Param(float, 150.0, unit="m", min=20, max=1000, label="Max distance",
                         help="FOLL_DIST_MAX: a follower further than this from the leader stops following")

    YAW = {"none": 0, "face leader": 1, "same as leader": 2, "direction of travel": 3}

    async def setup(self, swarm):
        ofs_type = 0 if "north" in self.turn_with.lower() else 1
        yaw = self.YAW.get(self.yaw.lower(), 2)
        core = swarm.core
        for f in list(swarm.member_ids):
            right, fwd, up = swarm.offsets.get(f, (0.0, 0.0, 0.0))
            ok = await core.param_set(f, "FOLL_ENABLE", 1)
            vals = {"FOLL_SYSID": swarm.leader_id, "FOLL_OFS_TYPE": ofs_type, "FOLL_OFS_X": fwd,
                    "FOLL_OFS_Y": right, "FOLL_OFS_Z": -up, "FOLL_ALT_TYPE": 1, "FOLL_YAW_BEHAVE": yaw,
                    "FOLL_DIST_MAX": self.max_distance}
            for name, val in vals.items():
                if not ok:
                    break
                ok = await core.param_set(f, name, val)
            if not ok:
                swarm.drop(f, "could not set FOLL_* parameters (is FOLLOW mode in this firmware?)")
        core.relays.setdefault(swarm.leader_id, set()).update(s for s in swarm.member_ids if s not in swarm.dropped)

    def tick(self, swarm, dt):
        # the autopilots do the flying; keep the relay list in step with who is still following
        rel = swarm.core.relays.setdefault(swarm.leader_id, set())
        for s in swarm.member_ids:
            if s in swarm.dropped:
                rel.discard(s)
            else:
                rel.add(s)
        # where each slot is, for the map and the error readout (FOLLOW itself flies there)
        L = swarm.leader_now()
        if L is None:
            return
        h = 0.0 if "north" in self.turn_with.lower() else L.heading
        for f in swarm.followers:
            swarm.targets[f.sysid] = swarm.slot(L, swarm.offsets.get(f.sysid, (0.0, 0.0, 0.0)), h)

    def teardown(self, swarm):
        rel = swarm.core.relays.get(swarm.leader_id)
        if rel is not None:
            rel.difference_update(swarm.member_ids)
            if not rel:
                swarm.core.relays.pop(swarm.leader_id, None)
