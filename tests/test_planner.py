"""Planner and plan-layer tests (no network)."""
import tempfile

import pytest
from shapely.geometry import LineString, Point, Polygon

from swarmctl import planner as P
from swarmctl.core import Core
from swarmctl.geo import LocalFrame, offset_ll
from swarmctl.missions import REGISTRY, load_plugins
from swarmctl.safety import Safety
from swarmctl.tasks import PlanConflict, TaskEngine
from swarmctl.vehicle import Vehicle

O = (-35.3632, 149.1652)
AREA = [offset_ll(*O, n, e) for n, e in [(20, -150), (60, 250), (-180, 300), (-220, -170)]]
NOFLY = [[offset_ll(*O, n, e) for n, e in [(-40, 40), (-40, 80), (-80, 80), (-80, 40)]]]


def drones(n, weights=None):
    out = [P.DroneInfo(i + 1, offset_ll(*O, -240, -60 + i * 20), weight=(weights or [1] * n)[i]) for i in range(n)]
    P.assign_transit_alts(out, 50, 5)
    return out


def survey(**kw):
    load_plugins()
    return REGISTRY["Grid survey"](**({"altitude": 40, "speed": 8, "lane_spacing": 20} | kw))


def test_split_cells_cover_area_without_overlap():
    m = survey()
    L = P.plan_layer(kind="split", mission=m, params=m.values(), area=AREA, nofly=NOFLY, drones=drones(5))
    f = LocalFrame(*AREA[0])
    cells = [Polygon([f.to_xy(*p) for p in ring]) for rings in L.cells.values() for ring in rings]
    for i, a in enumerate(cells):
        for b in cells[i + 1:]:
            assert a.intersection(b).area < 1.0
    usable = Polygon([f.to_xy(*p) for p in AREA]).difference(Polygon([f.to_xy(*p) for p in NOFLY[0]]).buffer(8))
    assert abs(sum(c.area for c in cells) - usable.area) / usable.area < 0.01


def test_weights_give_bigger_cells():
    m = survey()
    L = P.plan_layer(kind="split", mission=m, params=m.values(), area=AREA, nofly=[], drones=drones(2, [1, 3]))
    f = LocalFrame(*AREA[0])
    area = {s: sum(Polygon([f.to_xy(*p) for p in r]).area for r in rings) for s, rings in L.cells.items()}
    assert 2.7 < area[2] / area[1] < 3.3


def test_paths_avoid_nofly_and_stay_apart():
    m = survey()
    ds = drones(5)
    L = P.plan_layer(kind="split", mission=m, params=m.values(), area=AREA, nofly=NOFLY, drones=ds)
    f = LocalFrame(*AREA[0])
    zone = Polygon([f.to_xy(*p) for p in NOFLY[0]])
    paths = {}
    for d in ds:
        path = P.path_of(L.missions[d.sysid], d.home)
        paths[d.sysid] = path
        xy = [f.to_xy(a, b) for a, b, _ in path]
        assert not any(LineString([a, b]).intersects(zone) for a, b in zip(xy, xy[1:]))
    assert P.separation_check(paths) == []


def test_fence_contains_whole_path():
    m = survey()
    ds = drones(3)
    L = P.plan_layer(kind="split", mission=m, params=m.values(), area=AREA, nofly=NOFLY, drones=ds)
    f = LocalFrame(*AREA[0])
    for d in ds:
        incl = Polygon([f.to_xy(*p) for p in L.fences[d.sysid]["inclusion"]])
        for lat, lon, _ in P.path_of(L.missions[d.sysid], d.home):
            assert incl.buffer(0.5).contains(Point(f.to_xy(lat, lon)))


def test_crossing_homes_flagged():
    """Two drones whose transit paths cross at the same altitude must be flagged."""
    a = [(*offset_ll(*O, 0, 0), 0), (*offset_ll(*O, 0, 0), 30), (*offset_ll(*O, 0, 200), 30)]
    b = [(*offset_ll(*O, 100, 100), 0), (*offset_ll(*O, 100, 100), 30), (*offset_ll(*O, -100, 100), 30)]
    assert P.separation_check({1: a, 2: b}, stagger_s=0.0)


@pytest.fixture
def engine():
    load_plugins()
    core = Core(tempfile.mkdtemp())
    for i in range(1, 5):
        v = Vehicle(i)
        v.home = offset_ll(*O, -240, -60 + i * 20)
        v.lat, v.lon = v.home
        core.vehicles[i] = v
    return TaskEngine(core, Safety(core))


def test_individual_layers_coexist_with_different_settings(engine):
    """Heterogeneous fleet: each drone its own plan, mission settings and area."""
    a1 = [offset_ll(*O, n, e) for n, e in [(0, 0), (0, 100), (-80, 100), (-80, 0)]]
    a2 = [offset_ll(*O, n, e) for n, e in [(0, 150), (0, 250), (-80, 250), (-80, 150)]]
    L1 = engine.plan(kind="individual", mission_type="Grid survey", params={"altitude": 30, "lane_spacing": 10},
                     area=a1, nofly=[], drones=[1])
    L2 = engine.plan(kind="individual", mission_type="Grid survey", params={"altitude": 60, "lane_spacing": 30},
                     area=a2, nofly=[], drones=[2])
    assert len(engine.layers) == 2
    assert L1.stats[1]["lanes"] > L2.stats[2]["lanes"]
    assert {i.alt for i in L1.missions[1] if i.kind == "lane"} == {30}
    assert {i.alt for i in L2.missions[2] if i.kind == "lane"} == {60}


def test_replanning_a_drone_needs_confirmation(engine):
    L1 = engine.plan(kind="split", mission_type="Grid survey", params={}, area=AREA, nofly=[], drones=[1, 2, 3])
    a = [offset_ll(*O, n, e) for n, e in [(0, 0), (0, 100), (-80, 100), (-80, 0)]]
    with pytest.raises(PlanConflict):
        engine.plan(kind="individual", mission_type="Grid survey", params={}, area=a, nofly=[], drones=[2])
    L2 = engine.plan(kind="individual", mission_type="Grid survey", params={}, area=a, nofly=[], drones=[2], replace=True)
    assert engine.layers[L1.id].drones == [1, 3] and L2.drones == [2]
    engine.layers[L1.id].status = "running"
    with pytest.raises(ValueError):
        engine.plan(kind="individual", mission_type="Grid survey", params={}, area=a, nofly=[], drones=[1], replace=True)


def test_individual_requires_one_drone(engine):
    with pytest.raises(ValueError):
        engine.plan(kind="individual", mission_type="Grid survey", params={}, area=AREA, nofly=[], drones=[1, 2])
