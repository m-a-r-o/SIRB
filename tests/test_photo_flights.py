"""Surveys flown end to end in the Fast simulator, judged by where the photos were taken."""
import asyncio
import math

import pytest

from swarmctl.vehicle import AUTO

from .flying import F, Rig, ll, report, wait_for

AREA = [(-60, 60), (160, 60), (160, 220), (-60, 220)]
SMALL = [(-30, 40), (30, 40), (30, 180), (-30, 180)]          # 3 lines at 50 m


def judge(L, r, tolerance):
    step = L.info["photo_step"]
    assert not r["stray"], f"photos away from the survey lines: {r['stray'][:5]}"
    assert not r["short"], r["short"][:3]
    assert r["lines"] == sum(s["lanes"] for s in L.stats.values())
    assert max(r["spacing"]) <= step + tolerance and min(r["spacing"]) >= step - tolerance
    assert r["photos"] >= L.info["photos"] - r["lines"]


@pytest.mark.asyncio
@pytest.mark.parametrize("n,cross,trigger", [(1, False, "distance"), (3, False, "distance"), (5, False, "time"),
                                             (1, True, "time"), (3, True, "distance"), (5, True, "distance")])
async def test_grids_photograph_every_line(n, cross, trigger):
    async with Rig("fast", n, speedup=10) as rig:
        L = rig.plan(AREA, altitude=50, speed=5, side_overlap=60 if n < 5 else 75, cross=cross, trigger=trigger, heading=0)
        await rig.fly(L, 90)
        judge(L, report(L, rig), 0.8)


@pytest.mark.asyncio
async def test_pause_mid_line_leaves_no_gap_and_takes_no_extra_photos():
    async with Rig("fast", 1, speedup=5) as rig:
        L = rig.plan(SMALL, altitude=50, speed=8, heading=0)
        await rig.write(L)
        await rig.tasks.launch(L.id)
        v, c = rig.v(1), rig.sim.ctrl["copters"][1]
        assert await wait_for(lambda: v.mode == AUTO and L.missions[1][v.mission_seq - 1].lane == 1 and len(v.photos) > 20, 60)
        await rig.safety.pause({"type": "fleet"})
        assert await wait_for(lambda: c.cam_dist == 0, 5)
        n = len(c.photos)
        await asyncio.sleep(1.5)
        assert len(c.photos) == n
        await rig.safety.resume({"type": "fleet"})
        assert await wait_for(lambda: abs(c.cam_dist - L.info["photo_step"]) < 1e-4, 5) and c.speed == 8
        await rig.finish(L, 90)
        r = report(L, rig)
        assert not r["short"] and max(r["spacing"]) <= 10.8 and not r["stray"]


@pytest.mark.asyncio
async def test_moved_while_paused_flies_the_line_again():
    async with Rig("fast", 1, speedup=5) as rig:
        L = rig.plan(SMALL, altitude=50, speed=8, heading=0)
        await rig.write(L)
        await rig.tasks.launch(L.id)
        v = rig.v(1)
        assert await wait_for(lambda: v.mode == AUTO and L.missions[1][v.mission_seq - 1].lane == 1 and len(v.photos) > 20, 60)
        seq = v.mission_seq
        await rig.safety.pause({"type": "fleet"})
        await rig.flight.relocate(1, *F.to_ll(20, 20), 50)
        assert await wait_for(lambda: 1 not in rig.flight.moves, 30)
        before = len(v.photos)
        await rig.safety.resume({"type": "fleet"})
        assert await wait_for(lambda: v.mission_seq < seq, 5)
        await rig.finish(L, 90)
        first = F.to_xy(*v.photos[before][1:3])
        a = L.missions[1][seq - 1 - 2]                 # start of the line: start, trigger on, end
        assert a.kind == "lane" and math.dist(first, F.to_xy(a.lat, a.lon)) < 3


@pytest.mark.asyncio
async def test_photos_stop_on_the_way_home():
    async with Rig("fast", 1, speedup=5) as rig:
        L = rig.plan(SMALL, altitude=50, speed=8, trigger="time")
        await rig.write(L)
        await rig.tasks.launch(L.id)
        v, c = rig.v(1), rig.sim.ctrl["copters"][1]
        assert await wait_for(lambda: len(v.photos) > 5, 60)
        await rig.tasks.abort(L.id)
        assert await wait_for(lambda: c.cam_time is None, 5)
        n = len(c.photos)
        assert await wait_for(lambda: not v.armed, 60) and len(c.photos) == n


@pytest.mark.asyncio
async def test_launch_says_what_is_missing_on_the_camera():
    async with Rig("fast", 2, speedup=4) as rig:
        L = rig.plan(AREA, altitude=50, gimbal=-90, commands=[{"when": "start", "command": 183, "p1": 1, "p2": 1500},
                                                             {"when": "start", "command": 181, "p1": 1, "p2": 1}])
        await rig.write(L)
        c = rig.sim.ctrl["copters"][2]
        c.params.update(CAM1_TYPE=0.0, MNT1_TYPE=0.0)
        why = await rig.tasks.camera_check(L.id)
        assert any("Servo output 1 is already used" in w for w in why[1]) and any("Relay 1 is not set up" in w for w in why[1])
        assert not any("camera" in w for w in why[1])
        assert any("CAM1_TYPE is 0" in w for w in why[2]) and any("No gimbal" in w for w in why[2])
        with pytest.raises(ValueError, match="Drone"):
            await rig.tasks.launch(L.id)
        assert not rig.v(1).armed and L.status == "uploaded"
        c.params.update(CAM1_TYPE=1.0)
        assert any("SERVOx_FUNCTION to 10" in w for w in (await rig.tasks.camera_check(L.id))[2])
        c.params.update(SERVO10_FUNCTION=10.0, CAM1_INTRVAL_MIN=5.0)
        assert any("one every 5 s" in w for w in (await rig.tasks.camera_check(L.id))[2])


@pytest.mark.asyncio
async def test_a_wrong_value_on_the_drone_fails_the_write_and_retry_fixes_it():
    from types import SimpleNamespace
    async with Rig("fast", 2, speedup=1) as rig:
        L = rig.plan(AREA, altitude=50)
        c = rig.sim.ctrl["copters"][2]
        c.corrupt = lambda it: SimpleNamespace(**{**vars(it), "param1": it.param1 + 5}) if it.command == 206 and it.param1 else it
        res = await rig.tasks.upload(L.id)
        assert res[1] == "ok" and "Photos by distance" in res[2] and "p1 is" in res[2]
        assert L.status == "saved"
        c.corrupt = None
        assert (await rig.tasks.upload(L.id, [2]))[2] == "ok" and L.status == "uploaded"
        # a command the firmware does not know is refused by name
        L.missions[2][3].command = 31337
        assert "it does not support this command at item 4 (Command 31337)" in (await rig.tasks.upload(L.id, [2]))[2]
