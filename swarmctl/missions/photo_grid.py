"""Photo grid: Divided grid, Cross grid and Single drone. The camera, height and overlaps set the lines."""
from swarmctl import survey
from swarmctl.missions import MissionType, Param


class PhotoGrid(MissionType):
    name = "Photo grid"
    description = "Overlapping photos of an area, on one grid or two at right angles."
    hidden = True               # it is the Divided grid, Cross grid and Single drone buttons

    cross = Param(bool, False, help="Fly the area again at right angles")
    passes = Param(str, "together", label="Directions", help="together = one drone per direction, timed to cross apart | each = every drone flies both")
    camera = Param(dict, None, help="Preset name, or sensor size, image size and focal length")
    altitude = Param(float, 60.0, unit="m", min=5, max=120, label="Height", help="Above the launch spot")
    front_overlap = Param(float, 80.0, unit="%", min=0, max=95)
    side_overlap = Param(float, 70.0, unit="%", min=0, max=95)
    speed = Param(float, 5.0, unit="m/s", min=1, max=20)
    heading = Param(float, None, unit="°", label="Grid angle", help="Direction of the lines from north. Blank = along the longest edge")
    margin = Param(float, 0.0, unit="m", min=0, max=200, advanced=True, help="Photograph this far past the edge of the area")
    gimbal = Param(float, None, unit="°", min=-90, max=0, label="Gimbal angle", advanced=True,
                   help="-90 = straight down. Blank = leave the camera as it is")
    trigger = Param(str, "distance", label="Photos by", help="distance | time | off")
    line_spacing = Param(float, None, unit="m", min=1, advanced=True, help="Set by hand. Blank = from the side overlap")
    battery_min = Param(float, survey.DEFAULT_BATTERY_MIN, unit="min", min=1, max=240, label="Battery flight time", advanced=True,
                        help="Used for drones with no flight time of their own in the Fleet list")
    commands = Param(list, None, advanced=True, help="Extra commands: {when, command, p1..p4, x, y, z, frame}")

    def __init__(self, **values):
        super().__init__(**values)
        if self.trigger not in ("distance", "time", "off"):
            raise ValueError("Photos by must be distance, time or off")
        if self.passes not in ("together", "each"):
            raise ValueError("Directions must be together or each")
        if self.gimbal is not None and self.gimbal != int(self.gimbal):
            raise ValueError("Gimbal angle must be a whole number of degrees")

    def title(self, kind, drones) -> str:
        return "Cross grid" if self.cross else f"Drone {drones[0].sysid}" if kind == "individual" else "Divided grid"

    def plan_layer(self, **req):
        return survey.plan_photo_layer(mission=self, **req)
