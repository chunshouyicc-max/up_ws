import sys
from pathlib import Path
from dataclasses import replace
import numpy as np
import pytest
import yaml
from br_bringup.mechanism import Feedback, Placement, History, geometry, footprint
from br_bringup.w5500 import Clock, feedback, action, unpack, ACTION

root = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(root / "tests/integration"))
from w5500_bench import config


def sample(t=0):
    return Feedback(t, (0.0,) * 5 + (-0.201, 0.0, 0.0, 0.20, 0.4), 1, 7, 0)


def test_no_measured_config():
    c = config(root)
    c["calibrated"] = False
    with pytest.raises(ValueError):
        History(c)


def test_clock():
    s = sample()
    c = Clock(0)
    assert c.decode(feedback(65535, 2**32 - 2, s), (2**32 - 2) / 1000).load == 1
    data = feedback(0, 8, s)
    now = (2**32 + 8) / 1000
    assert c.decode(data, now).stamp == pytest.approx(now)
    with pytest.raises(ValueError):
        c.decode(data, now)
    with pytest.raises(ValueError):
        Clock(0).decode(data, 1.0)


def test_crc():
    a = action(123, "PREPARE")
    assert unpack(a, 36, ACTION) == (123, 1, 100)
    for i in range(len(a)):
        damaged = bytearray(a)
        damaged[i] ^= 1
        with pytest.raises(ValueError):
            unpack(damaged, 36, ACTION)


@pytest.mark.parametrize("flag", [0, 3, 15, 23])
def test_invalid(flag):
    c = config(root)
    with pytest.raises(ValueError):
        geometry(c, replace(sample(), flags=flag))


def test_motion_and_occlusion():
    c = config(root)
    h = History(c)
    a = sample()
    h.push(a)
    h.push(replace(a, stamp=0.02, q=(0.002,) * 4 + (0.004,) + a.q[5:]))
    mid = h.at(0.01)
    frames, boxes = geometry(c, mid)
    assert frames["chassis"][2, 3] == pytest.approx(0.001)
    assert frames["sky_wrist"][2, 3] == pytest.approx(0.321)
    assert footprint(boxes)[0] > 0.6
    pts = np.array(
        [frames["sky_center"][:3, 3] - [0, 0, 0.001], [0.65, 0.38, 0.54], [1.6, 0, 0.54]]
    )
    np.testing.assert_array_equal(h.classify(pts, np.array([0, 1, 2]), 0.01, np.eye(4)), [1, 0, 0])
    with pytest.raises(ValueError):
        h.at(0.08)
    rear, boxes = geometry(c, replace(a, load=2))
    assert "earth_cube_1" in rear
    assert "earth_cube_1" not in frames
    with pytest.raises(ValueError):
        h.push(replace(a, stamp=0.04, q=(0.2,) + a.q[1:]))
    assert not h.buffer


def test_permission():
    c = config(root)
    ctl = Placement(c)

    def step(t, flat=True, eta=1, clear=True):
        return ctl.tick(t, sample(t), (0.1, 0, 0), eta, flat, clear, 1.7, False, False)

    assert step(0, False) == "CARRY"
    assert step(0.1, eta=4) == "CARRY"
    assert step(0.2) == "PREPARE"
    assert step(0.3, clear=False) == "ABORT"
    assert step(0.4) == "ABORT"


def test_stale():
    ctl = Placement(config(root))
    assert ctl.tick(1, sample(), (0, 0, 0), 1, True, True, 1.7, True, True) == "ABORT"


@pytest.mark.parametrize("loss", [0.0, 0.15, 0.3])
def test_los_and_parallel_lift(loss):
    from br_bringup.mission_route import LIMITS
    from multi_robot_navigation.core.omni import OmniLOS

    c = config(root)
    ctl = Placement(c)
    p = [0.0, 0.0, 0.0, 0.0]
    v = (0.0, 0.0, 0.0)
    goal = [1.5, 0.0, 0.0, 0.0]
    track = OmniLOS(p, goal, [], dict(LIMITS, vx_max=0.20), 0.05, 5)
    stage = None
    stopped = False
    overlap = 0
    z = 0.0
    for i in range(500):
        t = i * 0.05
        if not stopped:
            v, stopped = track.step(p, v, t)
        vx = v[0] * (1 - loss)
        p[0] += vx * 0.05
        if stage in ("PREPARE", "READY"):
            z = min(0.12, z + 0.004)
            if vx > 0.02:
                overlap += 1
        ready = z >= 0.12
        ack = 2 if stage == "PLACE" else int(ready)
        feedback = Feedback(
            t,
            (0.0,) * 4 + (z, -0.201, 0.0, 0.0, 0.2, 0.4),
            0 if ack == 2 else 1,
            7 + 32 * ready + 128 * stopped + 64 * (ack == 2),
            ack,
        )
        stage = ctl.tick(
            t, feedback, (vx, 0, 0), max(0, goal[0] - p[0]) / 0.2, True, True, 1.7, stopped, stopped
        )
        assert stage != "ABORT"
        if stage == "PLACE":
            assert stopped and ready
        if stage == "DONE":
            break
    print(
        "LOS + lift",
        loss,
        "time",
        t,
        "overlap",
        overlap * 0.05,
        "error mm",
        1000 * (goal[0] - p[0]),
    )
    assert stage == "DONE" and overlap > 5 and abs(goal[0] - p[0]) <= 0.015


def test_firmware_coordinates():
    c = config(root)
    for x, expected in [(-0.201, 0.12), (-0.075, 0.31), (0.0, 0.45), (-0.138, 0.215)]:
        q = list(sample().q)
        q[5] = x
        frames, _ = geometry(c, replace(sample(), q=tuple(q)))
        assert frames["sky_wrist"][0, 3] == pytest.approx(expected)
    ctl = Placement(c)
    s = replace(sample(), q=(0.03,) * 4 + sample().q[4:])
    assert ctl.tick(0, s, (0.1, 0, 0), 1, True, True, 1.7, False, False) == "ABORT"
