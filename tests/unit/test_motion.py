"""Offline BR controller regression. Distances in metres, time stamps in ns."""
import csv
from math import dist, hypot, pi, radians
from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np
import pytest

from multi_robot_navigation.core.config_loader import load_yaml_config
from multi_robot_navigation.core.motion import BodyVelocity, ScanHistory
from multi_robot_navigation.core.motion_log import MotionLog
from multi_robot_navigation.core.omni import OmniLOS, rotate, wrap
from multi_robot_navigation.core.route import groups
from multi_robot_navigation.core.sweep import (ObstacleWait, blocked, inside_body, limit_exit,
                                                approach_limit)

CFG = load_yaml_config()['LosController']
DT = .05
ZERO = (0., 0., 0.)


@pytest.mark.parametrize('node,xy,split', [
    ({}, (2, 0), False), ({'transit': 'stop'}, (2, 0), True),
    ({'operation': {}, 'transit': 'pass'}, (2, 0), True),
    ({}, (1, 1), True), ({'transit': 'pass'}, (1, 1), False),
    ({'transit': 'pass'}, (0, 0), True), ({'transit': 'pass'}, (1.01, 0), True)])
def test_grouping(node, xy, split):
    pts = [SimpleNamespace(x=x,y=y) for x, y in [(0,0), (1,0), xy]]
    assert list(groups(pts, [node, {}])) == ([(0, 1), (1, 2)] if split else [(0, 2)])
    with pytest.raises(ValueError):
        list(groups(pts, [{'transit': 'wrong'}, {}]))


def test_jerk_and_no_stop_at_via():
    via = [(i,0,0,0) for i in range(1,6)]
    track = OmniLOS((0,0), (6,0,0,0), [], CFG, DT, 5, via=via)
    x, last_index, cmd, accel = 0., 0, ZERO, 0.
    for i in range(300):
        nxt, done = track.step((x,0,0,0),cmd,i,measured=cmd)
        new_a = (nxt[0]-cmd[0])/DT
        assert abs(new_a-accel) <= CFG['jerk']*DT + 1e-8
        accel, cmd = new_a, nxt
        if last_index != track.index:
            assert track.index == last_index+1 and cmd[0] > .45
            last_index += 1
        if done:
            break
        x += DT*cmd[0]
    assert done and last_index == 5 and abs(x-6) <= .015 and cmd == ZERO


@pytest.mark.parametrize('turn', [-1,1])
def test_approved_corner(turn):
    track = OmniLOS((0,0), (2,turn*2,0,0), [], CFG, DT, 5, via=[(2,0,0,0)])
    cmd = ZERO
    x = y = 0.
    near_corner = []
    for stamp in range(400):
        cmd,done = track.step((x,y,0,0), cmd, stamp, measured=cmd)
        assert dist((x,y), (min(2,x),turn*max(0,turn*y))) < .05
        assert min(abs(x-2), abs(y)) < .04
        if dist((x,y), (2,0)) < .05:
            near_corner.append(hypot(*cmd[:2]))
        if done:
            break
        x += DT*cmd[0]
        y += DT*cmd[1]
    assert done and .005 < min(near_corner) <= max(near_corner) < .2


def test_yaw_jerk_mixed_motion_and_reset():
    track = OmniLOS((0,0), (3,0,0,pi/2), [], CFG, DT, 5)
    cmd = prev = a = ZERO
    x = y = yaw = 0.
    for i in range(400):
        cmd,done = track.step((x,y,0,yaw),cmd,i)
        field = (*rotate(*cmd[:2],yaw), cmd[2])
        na = tuple((v-p)/DT for v,p in zip(field,prev))
        assert dist(na[:2],a[:2]) <= CFG['jerk']*DT+1e-7
        assert abs(na[2]-a[2]) <= CFG['yaw_jerk']*DT+1e-7
        a, prev = na, field
        x += DT*field[0]
        y += DT*field[1]
        yaw = wrap(yaw+DT*field[2])
        if i == 60:
            track.stop()
            cmd = prev = a = ZERO
        if done:
            break
    assert done and abs(yaw-pi/2) < radians(1)


def test_adaptive_and_feedback():
    def sample(y, measured):
        t = OmniLOS((0,0),(4,0,0,0),[],CFG,DT,5)
        t.step((1,y,0,0),(.5,0,0),1,measured=measured)
        return t.look
    assert CFG['omni_look_min'] <= sample(.12,(.25,0,0)) < sample(0,(.25,0,0)) < sample(0,(1.,0,0))
    assert sample(0,(1.,0,0)) == CFG['omni_look_max']
    t = OmniLOS((0,0),(0,0,0,0),[],CFG,DT,5)
    for stamp in range(10):
        assert not t.step(t.goal,ZERO,stamp,measured=(.1,0.,0.))[1]
    assert t.count == 0


def test_time_and_body_axes():
    v = BodyVelocity()
    assert v.update(0, (0.,0.,pi/2)) is None
    first = v.update(100000000, (.1,0.,pi/2))
    assert first == pytest.approx((0.,-1.,0.))
    assert v.update(100000000, (.1,0.,pi/2)) == first
    assert v.update(200000000, (1.,0.,pi/2)) is None
    assert v.update(600000000, (1.,0.,pi/2)) is None
    assert v.update(500000000, (1.,0.,radians(179))) is None
    assert v.update(600000000, (1.,0.,radians(-179)))[2] == pytest.approx(radians(20))


def test_history_reproject_expire_and_clear():
    h = ScanHistory(.4)
    empty = np.empty((0,2))
    h.add(100000000, np.array([[1.,.1]]), (1.,2.,0.))
    h.add(200000000, empty, (1.1,2.,0.))
    assert np.allclose(h.query(300000000,(1.1,2.,pi/2)), [[.1,-.9]])
    h.add(200000000, np.array([[1.,.1]]), (1.,2.,0.))
    assert not len(h.query(500000000,(1.,2.,0.)))
    h.add(600000000, np.array([[1.,.1]]), ZERO)
    h.add(700000000, empty, (1.,0.,0.))
    assert not len(h.frames)
    h.add(800000000, np.array([[1.,.1]]), ZERO)
    assert not len(h.query(1,ZERO))


def test_memory_blocks_one_frame_dropout_then_releases():
    history = ScanHistory(.4)
    raw = np.array([[.6,0.]])
    empty = np.empty((0,2))
    history.add(0,raw,ZERO)
    wait = ObstacleWait()
    wait.begin((.5,0,0),0,0.)
    for i in range(1,7):
        stamp = i*100000000
        history.add(stamp,empty,ZERO)
        assert wait.check(history.query(stamp,ZERO), stamp, i*.1, current=empty) == (
            'clear' if i == 6 else 'wait')
    assert wait.command is None


def test_directional_margin_and_obstacle_braking():
    left = np.array([[0.,.38]])
    assert blocked(left,0,.05,0) and blocked(left,.1,0,0) and blocked(left,0,-.1,.01)
    assert blocked(left,0,-.2,0)
    retreat = limit_exit(left, (0.,-.2,0.))
    assert retreat == (0.,-.1,0.) and not blocked(left,*retreat)
    for other in ((0.,-.38),(0.,-.44),(0.,.345)):
        assert blocked(np.vstack((left,other)),*retreat)
    assert inside_body(np.array([[0.,.345]]))
    assert approach_limit(left, 0.,-.3,.2) == float('inf')
    front = np.array([[1.,0.]])
    assert 0 < approach_limit(front,.5,0.,.2) < .5
    assert approach_limit(front,0.,.5,.2) == float('inf')


def test_motion_log(tmp_path):
    log = MotionLog(tmp_path,Mock())
    log.add((1, 'segment','TRACK'))
    log.close()
    with log.path.open() as f:
        row = next(csv.DictReader(f))
    assert row['state'] == 'TRACK' and 'lio_vx' in row


def test_point_menu_policy_and_edge_invalidation(tmp_path,monkeypatch):
    import json
    import sys
    from br_bringup import menu
    from br_bringup.geometry import pose
    from br_bringup.survey import node
    field = tmp_path/'field'
    field.mkdir()
    (field/'catalog.yaml').write_text('{}')
    (field/'start_poses.yaml').write_text('{}')
    graph = {'nodes': {key:node(pose([i,0,0,0,0,0])) for i,key in enumerate('AB')}, 'edges':[]}
    path = field/'topology_map.json'
    path.write_text(json.dumps(graph))
    monkeypatch.setattr(sys, 'argv', ['menu','field'])
    for k, v in dict(UP_WS=str(tmp_path), BR_SITE='school', BR_TEAM='red',
                     BR_START='ground1', BR_MAX_ERROR='.03').items():
        monkeypatch.setenv(k, v)
    for inputs, expected in [(['14','1','2','SAVE'],'pass'), (['8','1','1','VERIFIED'],'auto'),
                             (['14','1','3','SAVE'],'stop')]:
        replies = iter([*inputs,'0'])
        monkeypatch.setattr('builtins.input', lambda _: next(replies))
        menu.main()
        assert json.loads(path.read_text())['nodes']['A']['transit'] == expected
