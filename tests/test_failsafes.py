"""Failsafe settings check: grading rules, and reading them from a (simulated) drone on connect."""
import pytest

from swarmctl import failsafes
from tests.test_e2e import wait_for
from tests.test_launch import setup

GOOD = {"FS_THR_ENABLE": 1, "FS_GCS_ENABLE": 1, "BATT_FS_LOW_ACT": 2, "BATT_FS_CRT_ACT": 1,
        "BATT_LOW_VOLT": 14.0, "BATT_CRT_VOLT": 13.2, "BATT_LOW_MAH": 0, "BATT_CRT_MAH": 0, "THR_DZ": 100,
        "FENCE_ENABLE": 1, "FENCE_TYPE": 3, "FENCE_ACTION": 1, "FENCE_ALT_MAX": 100, "FENCE_RADIUS": 300}


def levels(p, cells=None):
    return {i["param"]: i["level"] for i in failsafes.assess(p, cells)}


def test_good_settings_pass():
    items = failsafes.assess(GOOD, 4)
    assert all(i["level"] == "ok" for i in items), items
    low = next(i for i in items if i["param"] == "BATT_FS_LOW_ACT")
    assert "3.50 V/cell" in low["text"] and "RTL" in low["text"]


def test_risky_settings_are_flagged():
    assert levels(dict(GOOD, FS_THR_ENABLE=0))["FS_THR_ENABLE"] == "bad"
    assert levels(dict(GOOD, FS_GCS_ENABLE=0))["FS_GCS_ENABLE"] == "check"
    assert levels(dict(GOOD, BATT_FS_CRT_ACT=5))["BATT_FS_CRT_ACT"] == "bad"        # terminate
    assert levels(dict(GOOD, THR_DZ=10))["THR_DZ"] == "check"
    assert levels(dict(GOOD, FENCE_ENABLE=0))["FENCE_ENABLE"] == "check"           # drone has no fence
    assert levels(dict(GOOD, FENCE_ACTION=0))["FENCE_ENABLE"] == "check"           # fence only reports
    # critical off but low set: worth a look, not unsafe
    assert levels(dict(GOOD, BATT_FS_CRT_ACT=0))["BATT_FS_CRT_ACT"] == "check"
    # an action with no trigger level never fires
    lv = levels(dict(GOOD, BATT_LOW_VOLT=0, BATT_LOW_MAH=0))
    assert lv["BATT_FS_LOW_ACT"] == "check"
    # no battery failsafe at all (ArduCopter's defaults): unsafe
    lv = levels(dict(GOOD, BATT_FS_LOW_ACT=0, BATT_FS_CRT_ACT=0))
    assert lv["BATT_FS_LOW_ACT"] == lv["BATT_FS_CRT_ACT"] == "bad"


def test_no_reply_is_check_not_ok():
    lv = levels({})
    assert set(lv.values()) == {"check"}


@pytest.mark.asyncio
async def test_read_on_connect_and_recheck():
    core, tasks, copters, sim = await setup(1)
    try:
        c, v = copters[0], core.vehicles[1]
        assert await wait_for(lambda: v.failsafes and v.failsafes.get("items"), 20), v.failsafes
        assert v.failsafes["bad"] == 0 and v.cells == 3
        assert v.to_dict()["failsafes"]["items"]
        c.params["FS_THR_ENABLE"] = 0
        c.params["BATT_FS_CRT_ACT"] = 5
        r = await failsafes.read(core, v)
        assert r["bad"] == 2
        assert any("Failsafe settings" in e["text"] for e in core.events if e.get("sysid") == 1)
    finally:
        sim.cancel()
        await core.stop()
