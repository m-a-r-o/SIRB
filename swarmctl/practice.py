"""First formation lesson. Fixed Fast simulator exercises with no transport or live core."""
from functools import lru_cache
from types import SimpleNamespace

from .behaviors import BehaviorRun, LeaderState
from .behaviors.formation import Formation
from .geo import bearing_deg, distance_m
from .simulator import AUTO, GUIDED, FakeCopter

SHAPES = {"v": ((8, -8, 0), (-8, -8, 0)), "line": ((8, 0, 0), (-8, 0, 0))}
SQUARE = ((0, 0), (0, 32), (32, 32), (32, 0))


class _Lesson:
    """Only the interface used by Formation.tick, with perfect local observations."""
    distance = staticmethod(distance_m)
    bearing = staticmethod(bearing_deg)
    slot = BehaviorRun.slot
    member_ids = (2, 3)

    def __init__(self, shape):
        self.copters = [FakeCopter(i, (0., 0.), []) for i in (1, 2, 3)]
        self.offsets = dict(zip((2, 3), SHAPES[shape]))
        self.behavior = Formation(turn_with="north (fixed)", feed_forward=False)
        self.behavior.setup(self)
        self.behavior.change = None     # the fixed starting places never cross, so there is nothing to plan
        for c, x in zip(self.copters, (0, 14, -14)):
            c.x, c.armed, c.speed = x, True, 4
            c.params["WPNAV_SPEED"] = 400.0       # AUTO starts at this speed
            c.set_mode(GUIDED)
            c.target = (x, 0, 10)

    def leader_now(self):
        c = self.copters[0]
        return LeaderState(*c.ll(), c.z, c.heading, *c.vel, age=0)

    @property
    def followers(self):
        return [SimpleNamespace(sysid=c.sysid, lat=c.ll()[0], lon=c.ll()[1], alt=c.z)
                for c in self.copters[1:]]

    def goto(self, v, lat, lon, alt, **_):
        c = self.copters[v.sysid - 1]
        c.target = (*c.xy(lat, lon), alt)

    def frames(self, count, form=True):
        frames = []
        for _ in range(count):
            if form:
                self.behavior.tick(self, 0.1)
            for c in self.copters:
                c.step(0.1)
            frames.append([[round(c.x, 2), round(c.y, 2), round(c.z, 2)] for c in self.copters])
        return frames

    def square(self):
        # The sample begins at corner 1. The last leg returns there exactly once.
        c = self.copters[0]
        c.mission[0] = [None]  # The fake AUTO implementation reserves item zero.
        for point in (*SQUARE[1:], SQUARE[0]):
            lat, lon = c.ll(*point)
            c.mission[0].append(SimpleNamespace(command=16, x=round(lat * 1e7),
                                                y=round(lon * 1e7), z=c.z))
        c.seq = 1
        c.set_mode(AUTO)
        frames, arrivals = [], []
        while c.mission_running and len(frames) < 500:
            previous = c.seq
            frames.extend(self.frames(1))
            if c.seq != previous:
                arrivals.append(len(frames) - 1)
        if len(arrivals) != 4:
            raise RuntimeError("Practice loop did not finish")
        frames.extend(self.frames(20))
        return frames, arrivals


@lru_cache(maxsize=len(SHAPES))
def first_formation(shape):
    lesson = _Lesson(shape)
    takeoff = lesson.frames(42, form=False)
    join = lesson.frames(42)
    route, arrivals = lesson.square()
    return dict(takeoff=takeoff, join=join, route=route, arrivals=arrivals, corners=SQUARE)
