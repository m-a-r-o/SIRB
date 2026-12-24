"""Camera maths and survey lines against answers worked out by hand."""
import math

import pytest
from shapely.geometry import Polygon, box
from shapely.ops import unary_union

from swarmctl import planner as P, survey
from swarmctl.camera import PRESETS, Camera, numbers, overlap
from swarmctl.geo import LocalFrame
from swarmctl.missions import REGISTRY, load_plugins

load_plugins()
F = LocalFrame(-35.3632, 149.1652)
CHECK = dict(sensor_w=13.2, sensor_h=8.8, image_w=5472, image_h=3648, focal=8.8, min_interval=2)


def ll(pts):
    return [F.to_ll(*p) for p in pts]


def plan(area, drones=1, nofly=(), **params):
    m = REGISTRY["Photo grid"](**{"camera": CHECK, "altitude": 100, "heading": 0, **params})
    ds = [P.DroneInfo(i + 1, F.to_ll(-30 + 6 * i, -30), transit_alt=50 + 5 * i) for i in range(drones)]
    return m.plan_layer(kind="split" if drones > 1 else "individual", area=ll(area), nofly=[ll(n) for n in nofly], drones=ds)


def lanes(mission):
    """[(start, end, photo spacing)] in metres, from the mission items alone."""
    out, start, on = [], None, 0
    for it in mission:
        if it.kind == "lane":
            p = F.to_xy(it.lat, it.lon)
            if start is None:
                start = p
            else:
                out.append((start, p, on))
                start = None
        elif it.command == 206:
            on = it.p1
    return out


def photo_points(mission):
    pts = []
    for a, b, d in lanes(mission):
        L = math.dist(a, b)
        for k in range(math.floor(L / d + 1e-6) + 1):
            pts.append((a[0] + (b[0] - a[0]) * k * d / L, a[1] + (b[1] - a[1]) * k * d / L))
    return pts


# ---- the maths
def test_marwans_check_numbers():
    n = numbers(Camera.from_dict(CHECK), 100, 80, 70, 8)
    assert n["width_m"] == pytest.approx(150) and n["length_m"] == pytest.approx(100)
    assert n["line_spacing_m"] == pytest.approx(45) and n["photo_spacing_m"] == pytest.approx(20)
    assert n["ground_detail_cm"] == pytest.approx(2.74, abs=0.005)
    assert n["max_speed"] == pytest.approx(10) and not n["too_fast"]


def test_portrait_swaps_width_and_length():
    n = numbers(Camera.from_dict({**CHECK, "portrait": True}), 100, 80, 70, 8)
    # 100 m across x 30% = 30 m lines; 150 m along x 20% = 30 m photos; the detail does not change
    assert (n["width_m"], n["length_m"]) == (pytest.approx(100), pytest.approx(150))
    assert n["line_spacing_m"] == pytest.approx(30) and n["photo_spacing_m"] == pytest.approx(30)
    assert n["ground_detail_cm"] == pytest.approx(2.74, abs=0.005) and n["max_speed"] == pytest.approx(15)


def test_another_camera_by_hand():
    # Sony a6000 with a 16 mm lens at 64 m: 23.5 x 64 / 16 = 94 m wide, 15.6 x 64 / 16 = 62.4 m long
    n = numbers(Camera.from_dict({"name": "Sony a6000, 16 mm"}), 64, 75, 60, 10)
    assert n["width_m"] == pytest.approx(94) and n["length_m"] == pytest.approx(62.4)
    assert n["line_spacing_m"] == pytest.approx(37.6) and n["photo_spacing_m"] == pytest.approx(15.6)
    assert n["ground_detail_cm"] == pytest.approx(9400 / 6000)


def test_height_and_ground_detail_are_inverses():
    for name in PRESETS:
        cam = Camera.from_dict({"name": name})
        assert cam.height_for(cam.ground_detail(73.0)) == pytest.approx(73.0)


def test_too_fast_warns_and_never_lowers_the_overlap():
    area = [(0, 0), (90, 0), (90, 200), (0, 200)]
    L = plan(area, speed=12)
    assert any("Too fast" in w and "10 m/s" in w for w in L.warnings)
    assert L.info["photo_spacing_m"] == 20 and {round(d, 6) for *_, d in lanes(L.missions[1])} == {20}
    assert not plan(area, speed=10).warnings


@pytest.mark.parametrize("bad", [{"focal": 0}, {"sensor_w": -1}, {"image_w": None}, {"min_interval": -2}])
def test_bad_cameras_are_refused(bad):
    with pytest.raises(ValueError):
        Camera.from_dict({**CHECK, **bad})


# ---- lines and photos
def test_rectangle_by_hand():
    # 90 m wide at 45 m lines = 2 lines, centred, so 22.5 m from each edge. 200 m long at 20 m = 11 photos each
    L = plan([(0, 0), (90, 0), (90, 200), (0, 200)])
    got = lanes(L.missions[1])
    assert sorted(round(a[0], 1) for a, _, _ in got) == [22.5, 67.5]
    assert L.stats[1]["photos"] == L.info["photos"] == 22 and len(photo_points(L.missions[1])) == 22
    # opposite directions, starting on the edge of the area
    assert (got[0][1][1] - got[0][0][1]) * (got[1][1][1] - got[1][0][1]) < 0
    assert abs(got[0][0][1]) < 0.1


def test_manual_line_spacing_says_what_overlap_it_gives():
    area = [(0, 0), (180, 0), (180, 200), (0, 200)]
    L = plan(area, line_spacing=60)
    assert L.info["line_spacing_m"] == 60 and L.info["side_overlap"] == pytest.approx(60)
    assert any("60% side overlap, not 70%" in w for w in L.warnings)
    assert any("leave gaps" in w for w in plan(area, line_spacing=160).warnings)


def test_margin_grows_the_area_by_that_much():
    L = plan([(0, 0), (90, 0), (90, 200), (0, 200)], margin=20)      # 130 x 240 m: 3 lines of 13 photos
    assert L.stats[1]["lanes"] == 3 and L.info["photos"] == 39


SHAPES = {
    "L": [(0, 0), (400, 0), (400, 120), (150, 120), (150, 350), (0, 350)],
    "triangle": [(0, 0), (380, 40), (90, 330)],
    "U": [(0, 0), (420, 0), (420, 300), (300, 300), (300, 110), (120, 110), (120, 300), (0, 300)],
    "sliver": [(0, 0), (500, 10), (505, 40), (0, 28)],
}


@pytest.mark.parametrize("shape", SHAPES)
@pytest.mark.parametrize("drones", [1, 3])
@pytest.mark.parametrize("heading", [0, 37, 90])
def test_odd_shapes_are_fully_photographed(shape, drones, heading):
    if shape == "sliver" and drones == 3 and heading == 90:
        with pytest.raises(ValueError, match="survey line"):
            plan(SHAPES[shape], drones, heading=heading)
        return
    L = plan(SHAPES[shape], drones, heading=heading)
    h = math.radians(heading)
    seen = []
    for m in L.missions.values():
        for x, y in photo_points(m):         # 150 m across the line, 100 m along it
            c = [(75, 50), (75, -50), (-75, -50), (-75, 50)]
            seen.append(Polygon([(x + a * math.cos(h) + b * math.sin(h), y - a * math.sin(h) + b * math.cos(h)) for a, b in c]))
    assert Polygon(SHAPES[shape]).difference(unary_union(seen)).area < 1


@pytest.mark.parametrize("n", [1, 2, 3, 5])
def test_dividing_the_area_changes_no_photo(n):
    """However many drones share it, the same photos are taken in the same places."""
    area = SHAPES["L"]
    one = sorted((round(x), round(y)) for x, y in photo_points(plan(area).missions[1]))
    many = sorted((round(x), round(y)) for m in plan(area, n).missions.values() for x, y in photo_points(m))
    assert len(one) == len(many)
    assert all(math.dist(a, b) < 2 for a, b in zip(one, many))


def test_no_fly_zone_splits_lines_and_is_never_entered():
    area = [(0, 0), (360, 0), (360, 300), (0, 300)]
    zone = [(150, 100), (210, 100), (210, 200), (150, 200)]
    for n in (1, 3):
        for cross in (False, True):
            L = plan(area, n, [zone], cross=cross)
            keep_out = Polygon(zone).buffer(7.5)
            from shapely.geometry import LineString
            for m in L.missions.values():
                path = [F.to_xy(p[0], p[1]) for p in P.path_of(m, (m[-1].lat, m[-1].lon))]
                assert not LineString(path).intersects(keep_out)
            # 8 lines at 22.5, 67.5 ... the zone plus its 8 m margin (142..218) crosses only the one at 157.5 and 202.5
            if not cross:
                assert sum(s["lanes"] for s in L.stats.values()) == 10


def test_cross_grid_is_two_grids_at_right_angles():
    # 180 x 100 m. Up: 4 lines of 6 photos = 24. Across: ceil(100/45) = 3 lines of 10 photos = 30
    L = plan([(0, 0), (180, 0), (180, 100), (0, 100)], cross=True)
    got = lanes(L.missions[1])
    up = [l for l in got if abs(l[0][0] - l[1][0]) < 0.1]
    across = [l for l in got if abs(l[0][1] - l[1][1]) < 0.1]
    assert (len(up), len(across), len(got)) == (4, 3, 7)
    assert [l in up for l in got] == [True] * 4 + [False] * 3        # one whole pass, then the other
    assert sorted(round(l[0][0], 1) for l in up) == [22.5, 67.5, 112.5, 157.5]
    assert sorted(round(l[0][1], 1) for l in across) == [5, 50, 95]
    assert L.info["photos"] == 24 + 30


@pytest.mark.parametrize("n", [2, 3, 5])
def test_cross_grid_photos_carry_on_across_the_join(n):
    area = [(0, 0), (450, 0), (450, 200), (0, 200)]
    L = plan(area, n, cross=True)
    rows = {}
    for m in L.missions.values():
        for a, b, d in lanes(m):
            if abs(a[1] - b[1]) < 0.1:
                k = math.floor(math.dist(a, b) / d + 1e-6)
                sign = 1 if b[0] > a[0] else -1
                rows.setdefault(round(a[1], 1), []).extend(a[0] + sign * d * i for i in range(k + 1))
    assert len(rows) == 5
    for xs in rows.values():
        xs.sort()
        assert all(abs((q - p) - 20) < 0.1 for p, q in zip(xs, xs[1:])), xs


def test_photos_only_on_the_lines():
    """The trigger goes on at the start of each line and off at its end: never on in a turn or on the way home."""
    for trigger, start, stop in (("distance", 206, 206), ("time", 2000, 2001)):
        L = plan(SHAPES["U"], 3, trigger=trigger, cross=True)
        for m in L.missions.values():
            on = False
            prev = None
            speed = 5
            for it in m:
                if it.command == 178:
                    speed = it.p2
                if it.command == 2000:     # 20 m apart at whatever speed this line is timed for
                    assert it.p2 * speed == pytest.approx(20, rel=0.002)
                if it.command == start and (it.p1 if start == 206 else it.p2) > 0:
                    assert prev.kind == "lane" and not on
                    on = True
                elif it.command == stop:
                    assert prev.kind == "lane" and on
                    on = False
                elif it.command == 16:
                    assert not on or (it.kind == "lane" and it.lane == prev_wp.lane)
                    prev_wp = it
                prev = it
            assert not on


def test_batteries_and_too_few_lines():
    L = plan([(0, 0), (900, 0), (900, 900), (0, 900)], battery_min=10)
    assert L.stats[1]["batteries"] == math.ceil(L.stats[1]["est_time_s"] / (600 * 0.8)) > 1
    assert any("one battery" in w for w in L.warnings)
    with pytest.raises(ValueError, match="Only 2 survey lines for 3 drones"):
        plan([(0, 0), (90, 0), (90, 200), (0, 200)], 3)


def test_commands_go_where_asked():
    cs = [{"when": "start", "command": 1000, "p1": -90}, {"when": "line_start", "command": 183, "p1": 9, "p2": 1900},
          {"when": "line_end", "command": 183, "p1": 9, "p2": 1100}, {"when": "end", "command": 2501}]
    m = plan([(0, 0), (90, 0), (90, 200), (0, 200)], commands=cs).missions[1]
    assert [i.command for i in m] == [22, 178, 16, 16, 1000, 183, 206, 16, 206, 183, 16, 183, 206, 16, 206, 183, 2501, 16, 16, 21]
    with pytest.raises(ValueError, match="take-off and landing itself"):
        plan([(0, 0), (90, 0), (90, 200), (0, 200)], commands=[{"when": "line_end", "command": 20}])
