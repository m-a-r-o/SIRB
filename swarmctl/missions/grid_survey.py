"""Grid (lawnmower) survey: the first mission type."""
from swarmctl.missions import MissionType, Param, items as mi


class GridSurvey(MissionType):
    name = "Grid survey"
    hidden = True               # replaced by Photo grid; kept so older saved plans and scripts still work
    description = "Parallel lanes across the area, for mapping and multispectral imaging."

    altitude = Param(float, 40.0, unit="m", min=5, max=120, help="Survey height above launch")
    speed = Param(float, 5.0, unit="m/s", min=1, max=15, help="2–5 m/s flies the lanes most accurately")
    lane_spacing = Param(float, 20.0, unit="m", min=2, help="Distance between lanes (set from camera footprint and overlap)")
    trigger_distance = Param(float, 0.0, unit="m", min=0, label="Photo interval", advanced=True,
                             help="Take a photo every this many metres along the lanes. Blank or 0 = Off")
    heading = Param(float, None, unit="°", label="Lane heading",
                    help="Direction the lanes run, in degrees from north. Fly into or across the wind. Blank = along the longest edge")

    def plan(self, cell, drone, ctx):
        lanes = ctx.lawnmower(cell, spacing=self.lane_spacing, start_near=drone.home)
        if not lanes:
            return
        transit = drone.transit_alt or self.altitude
        yield mi.takeoff(transit)
        yield mi.speed(self.speed)

        # out to the first lane at this drone's own transit altitude
        for p in ctx.route(drone.home, lanes[0].start):
            yield mi.waypoint(p, transit, kind="transit")
        yield mi.waypoint(lanes[0].start, transit, kind="transit")

        if self.trigger_distance:
            yield mi.camera_trigger(self.trigger_distance)
        prev = None
        for lane in lanes:
            if prev is not None:
                for p in ctx.route(prev.end, lane.start):
                    yield mi.waypoint(p, self.altitude, kind="connector")
            yield mi.waypoint(lane.start, self.altitude, lane=lane.index, kind="lane")
            yield mi.waypoint(lane.end, self.altitude, lane=lane.index, kind="lane")
            prev = lane
        if self.trigger_distance:
            yield mi.camera_trigger(0)

        # climb back to transit altitude, fly home around no-fly zones, land
        yield mi.waypoint(prev.end, transit, kind="transit")
        for p in ctx.route(prev.end, drone.home):
            yield mi.waypoint(p, transit, kind="transit")
        yield mi.waypoint(drone.home, transit, kind="transit")
        yield mi.land(drone.home)
