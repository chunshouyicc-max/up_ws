import math

import pytest
import yaml
from pathlib import Path

from br_bringup.survey import operation_node, operation_table
from multi_robot_navigation.core.config_loader import load_yaml_config
from multi_robot_navigation.core.omni import OmniLOS, rotate, wrap

TOOLS = yaml.safe_load((Path(__file__).resolve().parents[2]/'field/robot.yaml').read_text())['tools']
CFG = load_yaml_config()['LosController']
DT = .05


def simulate(track, start):
    x, y, z, yaw = start
    cmd = (0., 0., 0.)
    velocity = (0., 0.)
    rows = []
    for stamp in range(800):
        old_w = cmd[2]
        cmd, done = track.step((x, y, z, yaw), cmd, stamp)
        v = rotate(*cmd[:2], yaw)
        assert math.dist(v, velocity) <= CFG['ax']*DT+1e-8
        assert abs(cmd[2]-old_w) <= CFG['ayaw']*DT+1e-8
        assert math.hypot(*v) <= CFG['vx_max']+1e-8
        assert abs(cmd[2]) <= CFG['wz_max']+1e-8
        velocity = v
        rows.append((x, y, yaw, *cmd))
        if done:
            return rows
        x += DT*v[0]
        y += DT*v[1]
        yaw = wrap(yaw+DT*cmd[2])
    pytest.fail(track.status)


@pytest.mark.parametrize('x,y,yaw,index,sign', [
    (0, 2, 0, 4, 1), (-2, 0, 0, 3, -1), (2, 0, math.pi/2, 4, -1)])
def test_body_axes(x, y, yaw, index, sign):
    rows = simulate(OmniLOS((0, 0), (x, y, 0, yaw), [], CFG, DT, 5), (0, 0, 0, yaw))
    assert sign*rows[0][index] > 0
    assert all(abs(row[5]) < 1e-9 for row in rows)


@pytest.mark.parametrize('length,angle', [(2, 90), (3, -90), (5, 180), (10, -180)])
def test_turn_and_track(length, angle):
    track = OmniLOS((0, 0), (length, 0, 0, math.radians(angle)), [], CFG, DT, 5)
    rows = simulate(track, (0, 0, 0, 0))
    assert max(abs(row[1]) for row in rows) < .02
    assert any(abs(w) > .1 and math.hypot(vx, vy) > .1 for _, _, _, vx, vy, w in rows)
    assert abs(wrap(rows[-1][2]-math.radians(angle))) < math.radians(1)


def test_wrap_and_same_point():
    track = OmniLOS((1, 1), (1, 1, 0, math.radians(-170)), [], CFG, DT, 5)
    rows = simulate(track, (1, 1, 0, math.radians(170)))
    assert all(r[5] >= 0 and r[3:5] == (0., 0.) for r in rows)


@pytest.mark.parametrize('tool,sign', [('sky', 1), ('earth', -1)])
def test_tool(tool, sign):
    tools = {tool:dict(distance_m=.73, lateral_m=.08)}
    item = operation_node(tools, tool, [2., 1., .9], math.pi/2)
    graph = {'nodes': {'work': item}}
    ops = operation_table(graph, tools)
    goal = ops[0]['goal']
    assert goal[:3] == pytest.approx([2.+sign*.08, .27, .9])
    assert math.sin(goal[3]) == pytest.approx(sign)
    track = OmniLOS((0, 0), goal, ops, CFG, DT, 5)
    assert track.tool == tool
    x, y, yaw = simulate(track, (0., .1, .9, 0.))[-1][:3]
    dx, dy = rotate(*ops[0]['offset'], yaw)
    assert math.hypot(x+dx-2, y+dy-1) < .015
    tools[tool]['distance_m'] += .01
    with pytest.raises(ValueError):
        operation_table(graph, tools)


def test_arrival_needs_new_frames_and_height():
    track = OmniLOS((0, 0), (0, 0, 0, 0), [], CFG, DT, 5)
    for i in range(10):
        assert not track.step((0, 0, .2, 0), (0, 0, 0), i)[1]
    for _ in range(10):
        assert not track.step(track.goal, (0, 0, 0), 10)[1]
    for stamp in range(11, 15):
        assert track.step(track.goal, (0, 0, 0), stamp)[1] == (stamp == 14)


def test_menu_recalibration(tmp_path, monkeypatch):
    import json
    import shutil
    import sys
    from br_bringup import menu

    field = tmp_path/'field'
    field.mkdir()
    for name in ('catalog.yaml', 'robot.yaml'):
        shutil.copy(Path(__file__).resolve().parents[2]/'field'/name, field)
    (field/'start_poses.yaml').write_text('{}')
    path = field/'topology_map.json'
    path.write_text('{"nodes": {}, "edges": []}')
    for k, v in dict(UP_WS=str(tmp_path), BR_SITE='school', BR_TEAM='red',
                     BR_START='ground1', BR_MAX_ERROR='.03').items():
        monkeypatch.setenv(k, v)
    monkeypatch.setattr(sys, 'argv', ['menu','field'])

    def select(angle):
        replies = iter(['13', '1', angle, '2', 'SAVE', '0'])
        monkeypatch.setattr('builtins.input', lambda _: next(replies))
        menu.main()
        return json.loads(path.read_text())

    graph = select('135')
    assert operation_table(graph, TOOLS)[0]['tool'] == 'earth'
    graph['edges'] = [{'from': 'L2_NW_earth', 'to': 'A'}, {'from': 'A', 'to': 'B'}]
    path.write_text(json.dumps(graph))
    assert select('140')['edges'] == [{'from': 'A', 'to': 'B'}]


def test_lever_arm_and_arrival():
    # Same base pose and sub-degree yaw error can still put the tool out of tolerance.
    item = operation_node(TOOLS, 'sky', [TOOLS['sky']['distance_m'], 0., 0.], 0.)
    ops = operation_table({'nodes': {'sky': item}}, TOOLS)
    track = OmniLOS((0., 0.), (0., 0., 0., 0.), ops, CFG, DT, 5)
    for stamp in range(6):
        _, done = track.step((0., .012, 0., math.radians(.9)), (0., 0., 0.), stamp)
        assert not done
    assert track.count == 0
    cmd, _ = track.step((0., .02, 0., 0.), (0., -.04, .08), 7)
    assert cmd[2] == pytest.approx(.03)
    assert cmd[1] == pytest.approx(-1.4*.02-.03*TOOLS['sky']['distance_m'])


def test_duplicate_operation_rejected():
    item = operation_node(TOOLS, 'earth', [1., 0., 0.], 0.)
    with pytest.raises(ValueError, match='重合'):
        operation_table({'nodes': {'work': item, 'other': item}}, TOOLS)
