from pathlib import Path
import json
import math
from unittest.mock import patch

import networkx as nx
import numpy as np
import pytest
import yaml
from geometry_msgs.msg import PoseStamped

from br_bringup import menu
from br_bringup.survey import node, solve, tower_targets, transform, write_safe
from br_bringup.geometry import pose
from br_bringup.wire import Receiver, frame
from multi_robot_navigation.core.sweep import blocked, project
from multi_robot_navigation.topology.topology_planner import TopologyPlanner

ROOT=Path(__file__).resolve().parents[1]


def test_transfer(tmp_path):
    refs={'A':[0,0,0,0,0,0], 'B':[2,0,0,0,0,0], 'C':[0,2,0,0,0,0]}
    catalog={'references':{},'targets':{**refs,'D':[1,2,.9,0,0,1.]}}
    fm=pose([1,-3,.2,0,0,.4])
    points={k:{'map_from_base':(np.linalg.inv(fm)@pose(v)).tolist()} for k,v in refs.items()}
    (tmp_path/'map.pcd').write_bytes(b'unit test')
    (tmp_path/'waypoints.yaml').write_text(yaml.safe_dump(dict(frame='map',points=points)))
    with patch('builtins.input',side_effect=['1','1','1','n','SAVE']):
        menu.survey(tmp_path,catalog,{'nodes':{}},{},.02)
    generated=json.loads((tmp_path/'candidates.json').read_text())['targets']
    np.testing.assert_allclose(fm@transform(generated['D']['map']),pose(catalog['targets']['D']),atol=1e-8)
    assert 'measured_field' in generated['A']


def test_mirror():
    towers=yaml.safe_load((ROOT/'field/catalog.yaml').read_text())['towers']
    t=tower_targets(towers,1.,math.radians(135))
    for k,pt in towers.items():
        x,y,z,_,_,a=t['L2_'+k+'_work']
        np.testing.assert_allclose([x+math.cos(a),y+math.sin(a),z],pt)


def test_backup(tmp_path):
    p=tmp_path/'settings'
    write_safe(p,'old')
    with pytest.raises(FileExistsError):
        write_safe(p,'wrong')
    write_safe(p,'new',replace=True)
    assert next(tmp_path.glob('settings.bak-*')).read_text()=='old'


def test_bad_geometry():
    rows=[dict(role=r,mx=x,my=y,mz=0,fx=x,fy=y,fz=0)
          for r,x,y in [('fit',0,0),('fit',.1,0),('check',0,1)]]
    with pytest.raises(ValueError,match='基线'):
        solve(rows,.03)


def test_wire():
    rx=Receiver()
    data=frame(65535,.3,enabled=True)
    for b in b'garbage'+data:
        rx.feed(bytes([b]),1.)
    assert rx.current(1.1)==(300,0,0)
    rx.feed(frame(0,.1,enabled=True)+data,1.1)
    assert rx.current(1.11)==(100,0,0)
    rx.feed(data[:-1]+bytes([data[-1]^1]),1.12)
    assert rx.current(1.13)==(0,0,0)
    rx.feed(frame(1,.3,enabled=True),2.)
    assert rx.current(2.16)==(0,0,0)
    rx.feed(b'',2.2)
    assert rx.seq is None
    with pytest.raises(ValueError):
        frame(1,float('nan'))


def test_guard():
    pts=project([[.6,0,.2],[0,0,.2],[0,.7,0]],np.eye(4))
    assert len(pts)==1
    assert blocked(pts,.5,0,0)
    assert not blocked(pts,-.5,0,0)
    assert blocked(np.array([[.48,0]]),0,0,1.5)
    assert blocked(np.array([[0,.5]]),0,.4,0)


class Graph:
    def __init__(self):
        self.graph=nx.Graph()
        for k,x,y,z in [('A',0,0,0),('B',1,0,0),('C',2,0,0),('D',1,0,.3)]:
            self.graph.add_node(k,**node(pose([x,y,z,0,0,0])))
        self.graph.add_weighted_edges_from([('A','D',.1),('D','C',.1),('A','B',1),('B','C',1)])

    def node_exists(self,k):
        return k in self.graph

    def get_all_nodes(self):
        return self.graph.nodes

    def get_node_pose(self,k):
        return self.graph.nodes[k]


def test_plan():
    planner=TopologyPlanner(Graph(),'field')
    location=PoseStamped()
    assert planner.plan('C',location)[1]==['B','C','C']
    assert planner.plan('D',location)==(None,None)
    location.pose.position.x=.5
    assert planner.plan('C',location)[1]==['B','C','C']
    location.pose.position.y=2.
    assert planner.plan('C',location)==(None,None)


def test_one_pose_guard():
    from br_bringup.survey import anchored
    fm=pose([2.,-1.,.7,0.,0.,1.5])
    mb=pose([.2,.3,0.,0.,0.,2.5])
    mc=[4.,4.,.2]
    fc=(fm@np.r_[mc,1.])[:3]
    t,err=anchored(mb,fm@mb,mc,fc,.03)
    np.testing.assert_allclose(t,fm,atol=1e-8)
    assert err<1e-7
    with pytest.raises(ValueError,match='拒绝'):
        anchored(mb,fm@mb,mc,fc+.3,.03)


def test_wait_transient_and_persistent():
    from multi_robot_navigation.core.sweep import ObstacleWait
    w = ObstacleWait()
    clear = np.empty((0,2))
    w.begin((.7,0.,0.),1,0.)
    assert w.check(clear,2,.1)=='wait'
    assert w.check(clear,2,.15)=='wait'
    assert w.check(clear,3,.2)=='wait'
    assert w.check(np.array([[.6,0.]]),4,.3)=='wait'
    assert [w.check(clear,i,i*.1) for i in (5,6,7)] == ['wait','wait','clear']
    assert w.command is None
    w.begin((.7,0.,0.),10,1.)
    assert w.check(np.array([[.345,0.]]),11,1.1)=='lock'
    w.begin((.7,0.,0.),12,1.)
    assert w.check(clear,13,3.)=='lock'


def test_sweep_culling_matches_unculled():
    rng = np.random.default_rng(444)
    for _ in range(150):
        xy = rng.uniform(-2,2,(12,2))
        vx,vy,w = rng.uniform(-1.2,1.2,3)
        count = math.ceil((math.hypot(vx,vy)+.57*abs(w))*.55/.025)
        expected = False
        for t in np.linspace(0,.55,count+1):
            a = pose([0,0,0,0,0,w*t])[:2,:2]
            v = np.array([vy,-vx])/w
            offset = (a-np.eye(2))@v
            if np.any(np.max(np.abs((xy-offset)@a),axis=1)<=.4):
                expected=True
                break
        assert blocked(xy,vx,vy,w)==expected
