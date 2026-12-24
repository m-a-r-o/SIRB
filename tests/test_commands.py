"""The command list and the mission read-back."""
import pytest
from pymavlink.dialects.v20 import ardupilotmega as mavlink

from swarmctl import commands as C
from swarmctl.planner import MissionItem
from swarmctl.tasks import _same, mission_tuples, readback_problem


def sample(c, frame=None):
    """A tuple with a value ArduPilot can keep in every field of command c."""
    v = dict.fromkeys(C.FIELDS, 0)
    for f in c.fields:
        d = f.describe()
        v[f.key] = f.options and list(f.options)[-1] or min(d["max"] if d["max"] is not None else 7, max(d["min"] or 0, 7))
        if f.kind == "f" and not f.options and c.id not in (18, 93):
            v[f.key] += 0.25 if d["max"] is None or v[f.key] + 0.25 <= d["max"] else 0
    if c.located:
        v.update(x=-353632001, y=1491652003, z=42.5)
    return (frame if frame is not None else 3 if c.located else 2, c.id, *(v[k] for k in C.FIELDS))


def test_numbers_match_mavlink():
    for c in C.CATALOGUE.values():
        assert getattr(mavlink, "MAV_CMD_" + c.name) == c.id
    assert all(a["command"] in C.CATALOGUE for q in C.QUICK for a in q["add"])


@pytest.mark.parametrize("cid", list(C.CATALOGUE))
def test_read_back_compares_every_value_and_the_frame(cid):
    c = C.CATALOGUE[cid]
    sent = sample(c)
    back = C.stored(sent)
    assert _same(sent, back)
    assert not _same(sent, (back[0], 16 if cid != 16 else 17, *back[2:]))
    assert not _same(sent, ((back[0] + 1) % 4, *back[1:]))
    for k in range(2, 9):                       # any one wrong value is caught
        wrong = list(back)
        wrong[k] += 1
        assert not _same(sent, tuple(wrong)), (c.name, C.FIELDS[k - 2])


def test_wrong_photo_distance_is_caught():
    sent = mission_tuples([MissionItem(206, p1=20, p3=1, frame=2)], (0, 0))
    assert readback_problem(sent, sent) == ""
    bad = [sent[0], (0, 206, 25.0, 0, 1, 0, 0, 0, 0)]
    assert "item 1 (Photos by distance): p1 is 25 instead of 20" in readback_problem(sent, bad)
    assert "1 items instead of 2" in readback_problem(sent, sent[:1])


def test_values_ardupilot_cannot_keep_are_refused():
    ok = lambda cid, **v: C.check(cid, 3 if C.located(cid) else 2, v)
    assert not ok(206, p1=12.5, p3=1)
    assert "whole number" in ok(1000, p1=-45.5)[0]
    assert "ignores p2" in ok(206, p1=20, p2=5)[0]
    assert ok(183, p1=9, p2=70000) and ok(183, p1=0, p2=1500) and ok(16, x=95)
    assert ok(18, p1=2.5) and not ok(18, p1=0.5) and ok(18, p1=1, p3=302)
    assert ok(203, x=300) and ok(0) and C.check(16, 1, {})
    assert not ok(31337, p1=1.25)               # a raw command is passed on: the drone decides


def test_plain_x_and_y_are_sent_as_they_are():
    it = MissionItem(203, lat=1, lon=0, frame=2)
    it.raw = True
    assert mission_tuples([it], (0, 0))[1][6:8] == (1, 0)
    assert mission_tuples([MissionItem(16, 1.23456789, 2)], (0, 0))[1][6] == 12345679      # rounded, not cut
