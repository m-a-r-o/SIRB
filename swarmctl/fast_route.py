"""Waypoint playback owned by the Fast simulator. No link or upload API."""
import math

from .behaviors.formation import Formation
from .geo import distance_m
from .simulator import GUIDED


def validate_route(sim, ids, leader, kind, route):
    fleet = sim.ctrl.get("copters", {}) if sim and sim.engine == "fast" else {}
    if leader not in fleet or not set(ids) <= fleet.keys() or kind != Formation.name:
        return "Routes require Fast simulator drones and the ground-driven formation."
    if not isinstance(route, dict) or type(route.get("loop")) is not bool:
        return "Choose an open or closed route."
    points = route.get("points")
    if not isinstance(points, list) or not (3 if route["loop"] else 2) <= len(points) <= 100:
        return "Use 2–100 points, at least 3 for a loop."
    origin = fleet[leader].ll()
    for i, p in enumerate(points):
        if (not isinstance(p, list) or len(p) != 2 or
                not all(type(x) in (int, float) and math.isfinite(x) for x in p) or
                abs(p[0]) > 90 or abs(p[1]) > 180 or distance_m(*origin, *p) > 2000):
            return "Keep each point within 2 km of the simulated leader."
        if (i or route["loop"]) and distance_m(*points[i-1], *p) < 1:
            return "Keep consecutive points at least 1 m apart."
    c = fleet[leader]
    if not c.airborne or c.mode != GUIDED:
        return "The simulated leader must be airborne in GUIDED. Check Group controls."
    return None


class FastRoute:
    """Advance only after the leader arrives and all simulated followers settle."""

    def __init__(self, run, leader, route):
        self.run = run
        self.leader = leader
        self.points = route["points"]
        self.order = list(range(len(self.points))) + ([0] if route["loop"] else [])
        self.index = -1
        self.target = None
        self.altitude = leader.z
        self.status = dict(route, current=None, state="Forming up")
        run.route = self.status

    def stop(self, reason="Route stopped"):
        c = self.leader
        if self.target is not None and c.mode == GUIDED and c.target is self.target:
            c.target = (c.x, c.y, c.z)
        self.status["state"] = reason
        self.status["current"] = None
        self.status["finished"] = True

    def tick(self):
        c, run = self.leader, self.run
        if (run.state != "running" or not c.airborne or c.mode != GUIDED or
                not run.leader or not run.leader.connected or run.leader.paused or
                len(run.followers) != len(run.member_ids) or
                (self.target is not None and c.target is not self.target)):
            self.stop()
            return
        if self.target and math.hypot(c.x-self.target[0], c.y-self.target[1]) > .1:
            return
        if getattr(run.behavior, "forming", False):
            self.status["state"] = "Forming up" if self.index < 0 else "Waiting for followers"
            return
        errors = [f["error_m"] for f in run.status()["followers"]]
        if any(e is None or e > 1.5 for e in errors):
            self.status["state"] = "Forming up" if self.index < 0 else "Waiting for followers"
            return
        self.index += 1
        if self.index == len(self.order):
            self.stop("Route complete · holding formation")
            return
        i = self.order[self.index]
        self.status.update(current=i, state=f"Flying to point {i+1} of {len(self.points)}")
        c.ff = None
        c.target = self.target = (*c.xy(*self.points[i]), self.altitude)
