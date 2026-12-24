"""Waypoints: the leader flies a route in AUTO and the swarm holds formation round it."""
from swarmctl import route
from swarmctl.missions import MissionType, Param


class Waypoints(MissionType):
    name = route.NAME
    description = "The leader flies a route you click on the map. The swarm follows in formation."
    hidden = True               # it is the Waypoints button
    needs_area = False

    points = Param(list, None, help="The route: {lat, lon, alt, speed, wait, actions} for each point")
    offsets = Param(dict, None, help="Each follower's place: {drone: [right, forward, up]} in metres from the leader")
    altitude = Param(float, 30.0, unit="m", min=5, max=120, label="Height", help="For points with no height of their own")
    speed = Param(float, 4.0, unit="m/s", min=0.5, max=15, help="For points with no speed of their own")
    photos_by = Param(str, "leader", label="Photos by", help="leader | swarm")
    battery_min = Param(float, 20.0, unit="min", min=1, max=240, label="Battery flight time", advanced=True)

    def __init__(self, **values):
        super().__init__(**values)
        if self.photos_by not in ("leader", "swarm"):
            raise ValueError("Photos by must be leader or swarm")

    def title(self, kind, drones) -> str:
        return "Waypoints"

    def plan_layer(self, **req):
        return route.plan_route_layer(mission=self, **req)
