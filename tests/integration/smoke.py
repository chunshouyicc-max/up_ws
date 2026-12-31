"""Isolated ROS graph. No physical sensors or drive endpoints."""
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import tempfile
import time

import numpy as np
import rclpy
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry, Path as NavPath, OccupancyGrid
from br_bringup.survey import operation_node
from sensor_msgs_py.point_cloud2 import create_cloud
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import Header, String
from tf2_ros import TransformBroadcaster, Buffer, TransformListener, TransformException
import yaml

from br_bringup.geometry import extrinsics, digest, xyzrpy, pose

assert os.environ.get('ROS_AUTOMATIC_DISCOVERY_RANGE') == 'LOCALHOST'
assert int(os.environ.get('ROS_DOMAIN_ID','0')) >= 100
case = os.environ.get('BR_TEST_CASE','good')
mode = 'slam' if case in ('slam','arena') else 'auto'
root = Path(os.environ['UP_WS'])
with tempfile.TemporaryDirectory() as tmp:
    field = Path(tmp)/'field'
    site = Path(tmp)/'maps/school'
    field.mkdir()
    site.mkdir(parents=True)
    robot = (root/'field/robot.yaml').read_text()
    (field/'robot.yaml').write_text(robot)
    ib, _ = extrinsics(yaml.safe_load(robot), yaml.safe_load((root/'src/FASTLIO2_ROS2/fastlio2/config/lio.yaml').read_text()))
    mi = np.linalg.inv(ib)
    start_x = 0.0 if case=='good' else 0.25
    start_y = 0.
    if case == 'arena':
        start_x,start_y = -4.75,-4.66
        (field/'arena_v4.yaml').write_text((root/'field/arena_v4.yaml').read_text())
        (field/'areas').mkdir()
        (field/'areas/school_red.yaml').write_text(yaml.safe_dump(dict(
            site='school',team='red',verified=True,
            levels={'ground':{'bounds':[-5.5,-5.5,-1.,0.]}})))
    (field/'start_poses.yaml').write_text(f'red_ground1: [{start_x},{start_y},0,0,0,0]')
    nodes = {k:dict(position=dict(x=x,y=0,z=0), orientation=dict(x=0,y=0,z=0,w=1))
             for k,x in [('A',0),('B',2)]}
    if case == 'arena':
        for k, x in [('A',start_x),('B',-2.5)]:
            nodes[k]['position'].update(x=x,y=start_y)
    if case == 'slam':
        tools = yaml.safe_load(robot)['tools']
        nodes['B'] = operation_node(tools, 'earth', [2., 0., 0.], 0.)
    (field/'topology_map.json').write_text(json.dumps(dict(nodes=nodes, edges=[{'from':'A','to':'B','verified':True}])))
    xyz = np.random.default_rng(111).uniform(-2,2,(1500,3))
    # Keep the forward swept volume clear in base_link.
    base = xyz @ np.linalg.inv(ib)[:3,:3].T + np.linalg.inv(ib)[:3,3]
    xyz[np.max(np.abs(base[:,:2]),axis=1)<1.5,1] += 4
    pcl = site/'map.pcd'
    np.savetxt(pcl, np.column_stack((xyz@mi[:3,:3].T+mi[:3,3],np.ones(len(xyz)))),header='VERSION .7\nFIELDS x y z intensity\nSIZE 4 4 4 4\nTYPE F F F F\nCOUNT 1 1 1 1\nWIDTH 1500\nHEIGHT 1\nPOINTS 1500\nDATA ascii', comments='')
    (site/'alignment.yaml').write_text(yaml.safe_dump(dict(field_from_map=[0]*6,map_sha256=digest(pcl))))
    if case == 'missing':
        pcl.unlink()
    if case == 'mismatch':
        pcl.write_text('changed')
    near_xyz = np.array([[0., 1.9, .20], [0., -1.9,.20]]) @ ib[:3,:3].T + ib[:3,3]
    if case == 'bad':
        # Valid PCD/hash, but geometry is in the wrong place.
        xyz += 8.0
    rclpy.init()
    n=rclpy.create_node('test_br')
    tx=TransformBroadcaster(n)
    buf=Buffer()
    listener=TransformListener(buf,n)
    cloud=n.create_publisher(PointCloud2,'/fastlio2/body_cloud',10)
    navigation=n.create_publisher(PointCloud2,'/fastlio2/navigation_cloud',2)
    filtered, grids = [], []
    n.create_subscription(PointCloud2,'/br/nav_cloud',lambda m:filtered.append(m.header.frame_id),1)
    n.create_subscription(OccupancyGrid,'/br/local_costmap',lambda m:grids.append(m.header.frame_id),1)
    odom=n.create_publisher(Odometry,'/fastlio2/lio_odom',10)
    goal=n.create_publisher(String,'/nav_goal_name',10)
    from rclpy.qos import QoSProfile, DurabilityPolicy
    sources=[]
    n.create_subscription(String,'/br/position_source',lambda m:sources.append(m.data),
                          QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
    from std_msgs.msg import Bool
    ready={}
    for part in ('controller','planner'):
        n.create_subscription(Bool, '/br/'+part+'_ready', lambda m,key=part:ready.update({key:m.data}), 1)
    speeds=[]
    plans = []
    n.create_subscription(NavPath, '/global_plan', plans.append, 10)
    sub=n.create_subscription(Twist,'/br/preview/cmd_vel',lambda m:speeds.append(m.linear.x),10)
    fields=[PointField(name=name,offset=i*4,datatype=7,count=1) for i,name in enumerate(['x','y','z','intensity'])]
    msg=create_cloud(Header(frame_id='body'),fields,np.column_stack((xyz,np.ones(len(xyz)))).astype('f4'))
    nav_msg=create_cloud(Header(frame_id='body'),fields,
                         np.column_stack((near_xyz,np.ones(len(near_xyz)))).astype('f4'))
    proc=subprocess.Popen(['ros2','launch','br_bringup','br.launch.py','mode:='+mode,'team:=red','timeout:=0.001' if case=='timeout' else 'timeout:=5.0'],
                          env=dict(os.environ,UP_WS=tmp),start_new_session=True)
    try:
        start=time.monotonic()
        sent=False
        ready_since=None
        while time.monotonic()-start<18:
            stamp=n.get_clock().now().to_msg()
            t=TransformStamped()
            t.header.frame_id='odom'
            t.child_frame_id='body'
            t.header.stamp=stamp
            t.transform.rotation.w=1.
            tx.sendTransform(t)
            msg.header.stamp=stamp
            od=Odometry(header=t.header,child_frame_id='body')
            od.pose.pose.orientation.w=1.
            odom.publish(od)
            cloud.publish(msg)
            nav_msg.header.stamp=stamp
            navigation.publish(nav_msg)
            for _ in range(12):
                rclpy.spin_once(n,timeout_sec=.003)
            try:
                tf=buf.lookup_transform('field','base_link',rclpy.time.Time())
            except TransformException:
                continue
            v=tf.transform.translation
            assert math.hypot(v.x-start_x,v.y-start_y,v.z)<.05, v
            age=(n.get_clock().now()-rclpy.time.Time.from_msg(tf.header.stamp)).nanoseconds*1e-9
            if age>0.2:
                ready_since=None
                continue
            if ready_since is None:
                ready_since=time.monotonic()
            if time.monotonic()-ready_since < .4:
                continue
            if not sent and len(ready)==2 and all(ready.values()) and goal.get_subscription_count() and sub.get_publisher_count():
                print('field pose:',v,flush=True)
                goal.publish(String(data='B'))
                sent=True
            if any(x>0 for x in speeds):
                break
            time.sleep(.04)
        assert sources[-1] == ('localization' if case=='good' else 'slam'), sources
        assert any(x>0 for x in speeds),speeds[-5:]
        timeout=time.monotonic()+1.2
        while time.monotonic()<timeout:
            rclpy.spin_once(n,timeout_sec=.04)
        assert filtered and filtered[-1]=='base_link'
        if case == 'arena':
            assert grids and grids[-1]=='field'
        assert plans and len(plans[-1].poses) == 2
        if case == 'slam':
            assert abs(plans[-1].poses[-1].pose.orientation.z) > .99
        assert len(speeds)>=5 and speeds[-5:]==[0.]*5,speeds[-5:]
        print(case, sources, 'PASS field localization, route, positive preview, stale TF stop')
    finally:
        proc.send_signal(signal.SIGINT)
        try:
            proc.wait(timeout=8)
        except subprocess.TimeoutExpired:
            os.killpg(proc.pid,signal.SIGTERM)
            proc.wait(timeout=5)
        n.destroy_node()
        rclpy.try_shutdown()
