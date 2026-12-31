"""P1 navigation processing and safety contracts. No sensor or drive IO."""
import json
import math
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np
import pytest
import yaml
from geometry_msgs.msg import PoseStamped, TransformStamped
from sensor_msgs.msg import PointField, PointCloud2
from sensor_msgs_py.point_cloud2 import create_cloud_xyz32
from std_msgs.msg import Header, String
from rclpy.time import Time

from br_bringup.areas import location, profile
from br_bringup.geometry import pose
from br_bringup.survey import node
from multi_robot_navigation.core.arena import Arena, Footprint
from multi_robot_navigation.core.cloud import clean, classify, self_masks, xyz_array
from multi_robot_navigation.core.bypass import decide, LocalPilot
from multi_robot_navigation.core.local_grid import MovingReturns, RollingGrid
from multi_robot_navigation.scripts.perception import Perception, make_cloud
from multi_robot_navigation.scripts.nav_scheduler import NavScheduler
from multi_robot_navigation.topology.topology_graph_data import TopologyGraphData
from multi_robot_navigation.topology.topology_planner import TopologyPlanner

ROOT = Path(__file__).resolve().parents[2]
MODEL = yaml.safe_load((ROOT/'field/arena_v4.yaml').read_text())
EMPTY = np.empty((0,2))
FLOOR = np.mgrid[-3:3:.10,-3:3:.10].reshape(2,-1).T
START = (-4.75,-4.66,0.,0.)
END = (-2.5,-4.66,0.,0.)
BOX = np.mgrid[-.175:.176:.05,-.175:.176:.05].reshape(2,-1).T+[1.15,0.]


def arena(team='red',foot=(.35,)*4):
    return Arena(dict(team=team,footprint=foot,model=MODEL,
                      levels={k:dict(bounds=[-5.5,-5.5,5.5,5.5]) for k in MODEL}))


def test_field_levels_team_obstacles_and_load():
    a,b = arena(),arena('blue')
    assert a.valid(START) and not b.valid(START)
    assert b.valid((4.7,-4.5,0,0))
    assert not a.valid((-4.7,5.,0.,0.))  # storage
    assert not a.valid((-.6,-4.25,0.,0.))  # ground public
    assert not a.valid((-2.,0.,0.,0.))  # L1 projection
    assert a.valid((-2.2,0.,.6,0.)) and not b.valid((-2.2,0.,.6,0.))
    assert a.valid((-3.45,-1.3,.6,0.)) and not a.valid((-3.45,-.4,.6,0.))
    assert not a.valid((-.7,2.45,.6,0.))  # L1 shared area closed
    assert not a.valid((0.,0.,.9,0.)) and not a.valid((1.,1.,.9,0.))
    assert a.valid((.85,0.,.9,0.)) and b.valid((.85,0.,.9,0.))
    assert not a.valid((1.15,0.,.9,0.))
    assert a.valid((1.05,0.,.9,0.)) and not a.valid((1.05,0.,.9,math.pi/4))
    with pytest.raises(ValueError):
        a.level(.3)
    assert not arena(foot=(.80,.35,.35,.35)).valid((.85,0,.9,0))
    with pytest.raises(ValueError):
        Footprint(.25,.35,.35,.35)


def test_footprint_prediction():
    a = arena()
    assert a.sweep((1.05,0.,.9,0.),(.2,0.,0.),EMPTY) == 'FIELD_BOUNDARY'
    assert a.sweep((1.05,0.,.9,0.),(0.,0.,.7),EMPTY) == 'FIELD_BOUNDARY'
    loaded = arena(foot=(.35,.85,.48,.48))
    assert loaded.sweep((-3.,-4.,0.,0.),(-.35,0.,0.),np.array([[-1.,.2]]))=='FOOTPRINT'


def test_site_without_measurements(tmp_path):
    from shutil import copy
    file = location(tmp_path,'school','red')
    file.parent.mkdir(parents=True)
    for name in ('arena_v4.yaml','robot.yaml'):
        copy(ROOT/'field'/name, tmp_path/'field'/name)
    assert profile(tmp_path,'school','red','empty') is None
    data = dict(site='school',team='red',verified=False,
                levels=dict(ground=dict(bounds=[-5.5,-5.5,-2.,-3.],
                                        exclude=[[-3.,-4.8,-2.4,-4.4]])))
    file.write_text(yaml.safe_dump(data))
    with pytest.raises(ValueError):
        profile(tmp_path,'school','red','empty')
    data['verified'] = True
    file.write_text(yaml.safe_dump(data))
    a = Arena(profile(tmp_path,'school','red','empty'))
    assert a.valid(START) and not a.valid(END)
    with pytest.raises(ValueError):
        profile(tmp_path,'school','red','earth')


def test_organized_cloud_padding_nan_and_endian():
    msg = PointCloud2(width=2,height=2,point_step=16,row_step=40,is_bigendian=True,
                      fields=[PointField(name=k,offset=i*4,datatype=7,count=1) for i,k in enumerate('xyz')])
    buf = bytearray(80)
    expected = np.arange(12,dtype=float).reshape(4,3)
    np.ndarray((2,2,3),dtype='>f4',buffer=buf,strides=(40,16,4))[:] = expected.reshape(2,2,3)
    msg.data = bytes(buf)
    assert np.array_equal(xyz_array(msg),expected)
    msg.data = bytes(buf[:60])
    with pytest.raises(ValueError):
        xyz_array(msg)
    with pytest.raises(ValueError):
        clean([[float('nan'),0.,.1]],np.eye(4))


def test_gravity_floor_fence_drop_filter_and_self_mask():
    z = .015*FLOOR[:,0]-.009*FLOOR[:,1]+.006
    slope = np.column_stack((FLOOR,z))
    tests = [[.50,0.,.064],[.61,0.,-.20],[.2,0.,.7],[.345,0.,.25],[.5,.2,.7]]
    masks = self_masks([[.46,.16,.65,.53,.23,.76]])
    xyz = clean(np.vstack((slope,tests)),np.eye(4),masks=masks)
    result, fit = classify(xyz)
    assert np.allclose(fit,[.015,-.009,.006])
    assert np.allclose(result[result[:,3]==1,:3], [tests[0],tests[3]])
    assert (result[:,3]==2).sum()==1 and (result[:,3]==0).sum()>100
    with pytest.raises(ValueError):
        self_masks([[-1,-1,0,1,1,1]])
    high,fit = classify(np.column_stack((FLOOR,np.full(len(FLOOR),.05))))
    assert fit is None and np.all(high[:,3]==1)


def test_depth_timestamp_extrinsic_and_tf():
    stamp = Time(nanoseconds=1000000000).to_msg()
    msg = create_cloud_xyz32(Header(stamp=stamp),[[0.,0.,1.],[0.,0.,0.]])
    obj = SimpleNamespace(depth=msg,tf=Mock(),masks=[],camera={'matrix':pose([.35,0,.70,-math.pi/2,0,-math.pi/2])})
    assert Perception.depth_at(obj,Time.from_msg(stamp)) == pytest.approx(np.array([[1.35,0,.70]]))
    assert Perception.depth_at(obj,Time.from_msg(Time(nanoseconds=1100000000).to_msg())) is None
    tf = TransformStamped()
    tf.transform.translation.x = -.1
    tf.transform.rotation.w = 1.
    obj.tf.lookup_transform_full.return_value = tf
    pts = Perception.depth_at(obj,Time.from_msg(Time(nanoseconds=1050000000).to_msg()))
    assert np.allclose(pts,[[1.25,0,.7]])
    obj.tf.lookup_transform_full.assert_called_once()
    fused,_ = classify(np.column_stack((FLOOR,np.zeros(len(FLOOR)))),pts)
    assert np.allclose(fused[fused[:,3]==1,:3],pts)
    assert make_cloud(fused,stamp).header.frame_id == 'base_link'


def test_motion_compensation_and_prediction():
    tracker = MovingReturns()
    for i in range(4):
        tracker.update(BOX-[.1*i,0],(.1*i,0.,0.),i*100000000)
    assert not len(tracker.future)  # ego motion
    tracker = MovingReturns()
    for i in range(4):
        tracker.update(BOX+[0.,.1*i],(0.,0.,0.),i*100000000)
    predicted = tracker.query((0.,0.,0.),320000000)
    assert len(predicted) and max(predicted[:,1]) > .9
    assert not len(tracker.query((0.,0.,0.),600000000))


def test_route_revalidation_and_unobserved_floor():
    a = arena()
    assert decide(a,START,END,EMPTY,EMPTY).state == 'DIRECT'
    assert decide(a,START,END,BOX,EMPTY).state == 'BLOCKED'
    first = decide(a,START,END,BOX,FLOOR)
    assert first.state == 'BYPASS' and len(first.path)>1 and np.allclose(first.path[-1],END[:2])
    assert decide(a,START,END,BOX,FLOOR,first.path).state=='KEEP'
    barrier = np.array([[1.15,y] for y in np.arange(-2.,2.,.05)])
    assert decide(a,START,END,barrier,FLOOR,first.path).state=='BLOCKED'
    assert decide(a,START,END,BOX,EMPTY,first.path).state=='BLOCKED'
    g = RollingGrid(a,START,BOX,FLOOR)
    assert not g.line(START,END) and not g.line(START,(100.,100.))
    assert set(np.unique(g.display)) >= {-1,100}


def test_cancelled_result_cannot_be_reused():
    pilot = LocalPilot(arena())
    job = Mock()
    pilot.job = job
    pilot.reset()
    job.cancel.assert_called_once()
    assert not pilot.job and not pilot.detour and not pilot.latest
    pilot.close()


def test_alternate_excludes_blocked_edge_and_can_retreat(tmp_path):
    file = tmp_path/'graph.json'
    coords = dict(A=(0,0),B=(2,0),C=(0,1),D=(2,1))
    file.write_text(json.dumps(dict(nodes={k:node(pose([*xy,0,0,0,0])) for k,xy in coords.items()},
                                    edges=[{'from':u,'to':v,'cost':1.} for u,v in ['AB','AC','CD','DB']])))
    g = TopologyGraphData(str(file),read_only=True)
    planner = TopologyPlanner(g,'field')
    p = PoseStamped()
    assert planner.plan('B',p)[1] == ['B','B']
    s = SimpleNamespace(_expected='123', is_navigating=True, current_index=0, routes=[['A','B']],
                        retrying=False, task_name='B',result=Mock(),_switch=Mock(),planner=planner)
    NavScheduler.route_blocked(s,String(data='{"token":"stale","leg":0}'))
    assert not planner.excluded
    NavScheduler.route_blocked(s,String(data='{"token":"123","leg":0}'))
    s._switch.assert_called_once_with('B')
    assert planner.plan('B',p)[1] == ['C','D','B','B']
    p.pose.position.x = 1.
    assert planner.plan('B',p)[1] == ['A','C','D','B','B']
    p.pose.position.y = .25
    assert planner.plan('B',p)==(None,None)


def test_cloud_motion_and_ego_turn():
    from multi_robot_navigation.core.motion import reproject
    measured = reproject(np.array([[1.,0.]]),(1.,2.,0.),(1.2,2.,math.pi/2))
    assert np.allclose(measured,[[0.,-.8]])
    moving = MovingReturns()
    for i in range(8):
        p = (.05*i,.02*i,.10*i)
        moving.update(reproject(BOX,(0.,0.,0.),p),p,i*100000000)
    assert not len(moving.future)


def test_same_xy_column_cannot_hide_other_classes():
    pts = np.column_stack((FLOOR,np.zeros(len(FLOOR))))
    dense = np.array([[1.,1.,.2],[1.,1.,-.2],[1.,1.,0.]])
    out, fit = classify(pts,dense)
    assert fit is not None
    close = np.linalg.norm(out[:,:2]-[1.,1.],axis=1) < .01
    assert set(out[close,3])=={0.,1.,2.}


def test_stop_is_not_skipped_by_replan(tmp_path):
    file = tmp_path/'graph.json'
    coords = dict(A=(0,0),B=(2,0),C=(0,1),D=(2,1),E=(3,0))
    nodes = {k:node(pose([*xy,0,0,0,0])) for k,xy in coords.items()}
    nodes['B']['transit']='stop'
    file.write_text(json.dumps(dict(nodes=nodes,
                                    edges=[{'from':u,'to':v,'cost':1.} for u,v in ['AB','AC','CD','DB','BE']])))
    planner = TopologyPlanner(TopologyGraphData(str(file),read_only=True),'field')
    s = SimpleNamespace(_expected='123',is_navigating=True,current_index=0,routes=[['A','B'],['B','E']],
                        retrying=False,task_name='E',result=Mock(),_switch=Mock(),planner=planner)
    NavScheduler.route_blocked(s,String(data='{"token":"123","leg":0}'))
    assert s.retry_tail == ['B','E']
    s._switch.assert_called_once_with('E')


def test_clear_evidence_is_counted_by_sensor_stamp():
    pilot = LocalPilot(arena())
    pilot._confirm('BLOCKED',10)
    for stamp in (10,11,11,12,11):
        pilot._confirm('DIRECT',stamp)
    assert pilot.clear_scans == 2
    pilot._confirm('DIRECT',13)
    assert pilot.clear_scans == 3
    pilot.close()
