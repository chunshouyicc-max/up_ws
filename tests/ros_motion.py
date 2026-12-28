"""Isolated closed loop with real scheduler, TF buffers, controller, CSV and preview topic."""
import csv
import json
import os
from pathlib import Path
import tempfile
import time

import rclpy
from geometry_msgs.msg import TransformStamped, Twist, TwistStamped
from nav_msgs.msg import Path as NavPath
from rclpy.executors import SingleThreadedExecutor
from sensor_msgs_py.point_cloud2 import create_cloud_xyz32
from std_msgs.msg import Header, String

from br_bringup.geometry import pose
from br_bringup.survey import node, operation_node, operation_table
from multi_robot_navigation.controllers.nav_controller import NavController
from multi_robot_navigation.scripts.nav_scheduler import NavScheduler
from multi_robot_navigation.topology.topology_graph_data import TopologyGraphData

assert os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] == 'LOCALHOST'
assert int(os.environ['ROS_DOMAIN_ID']) >= 100


def run(root):
    tools = {'sky': dict(distance_m=.65, lateral_m=0.)}
    graph = dict(nodes=dict(A=node(pose([0]*6)), B=node(pose([.3,0,0,0,0,0])),
                            C=operation_node(tools,'sky',[1.25,0.,0.],0.)),
                 edges=[{'from':a, 'to':b, 'cost':.3, 'verified':True} for a,b in ['AB','BC']])
    file = root/'topology.json'
    file.write_text(json.dumps(graph))
    os.environ.update(BR_OPERATIONS=json.dumps(operation_table(graph, tools)), BR_MOTION_LOG=str(root))
    rclpy.init(args=['--ros-args','-p','global_frame:=field','-p','omni:=true',
                     '-p','tf_timeout:=0.35','-p','cloud_guard:=true','-p','payload:=sky',
                     '-r','/cmd_vel:=/br/preview/cmd_vel'])
    ex = SingleThreadedExecutor()
    c = NavController()
    s = NavScheduler(TopologyGraphData(str(file), read_only=True))
    ex.add_node(c)
    ex.add_node(s)
    paths, done, speeds = [], [], []
    s.create_subscription(NavPath,'/nav_path',paths.append,10)
    c.create_subscription(String,'/navigation_complete',lambda m:done.append(m.data),10)
    s.create_subscription(Twist,'/br/preview/cmd_vel',lambda m:speeds.append(m.linear.x),10)
    wheel = s.create_publisher(TwistStamped, '/br/preview/wheel_twist',1)
    goal = c.create_publisher(String,'/nav_goal_name',1)
    deadline = time.monotonic()+13
    tf = TransformStamped()
    tf.header.frame_id, tf.child_frame_id = 'field','odom'
    tf.transform.rotation.w = 1.
    for client in (s,c):
        client.tf_buffer.set_transform_static(tf,'test')
    tf.header.frame_id, tf.child_frame_id = 'odom','base_link'
    x = 0.
    sent = False
    prev = time.monotonic()
    try:
        while time.monotonic() < deadline and not done:
            now = time.monotonic()
            vx = speeds[-1] if speeds else 0.
            x += vx*(now-prev)
            prev = now
            tf.transform.translation.x = x
            tf.header.stamp = c.get_clock().now().to_msg()
            for client in (s,c):
                client.tf_buffer.set_transform(tf,'test')
            c.cloud_cb(create_cloud_xyz32(Header(frame_id='body',stamp=tf.header.stamp),
                                          [[0.,1.7,.2]]))
            w = TwistStamped(header=Header(frame_id='base_link',stamp=tf.header.stamp))
            w.twist.linear.x = vx
            wheel.publish(w)
            if not sent and goal.get_subscription_count() and s.nav_path_pub.get_subscription_count() >= 2:
                goal.publish(String(data='C'))
                sent = True
            end = now+.025
            while time.monotonic() < end:
                ex.spin_once(timeout_sec=.003)
            assert not c._fault
        assert done == ['C'] and abs(.6-x) < .02, (done,x)
        assert len(paths) == 1 and len(paths[0].poses) == 3
        assert speeds[-1] == 0 and max(speeds) <= .75*1.2
        assert c.track.tool == 'sky'
    finally:
        ex.shutdown()
        s.destroy_node()
        c.destroy_node()
        rclpy.shutdown()
    with next(root.glob('motion-*.csv')).open() as f:
        rows = list(csv.DictReader(f))
    assert rows[-1]['state'] == 'ARRIVED' and rows[-1]['tool'] == 'sky'
    assert {r['leg'] for r in rows} == {'1','2'}
    assert all(float(r['cmd_vx']) > .05 for r in rows if .26 < float(r['field_x']) < .34)
    assert any(float(r['lio_vx'] or 0) > .05 and float(r['sim_vx'] or 0) > .05 for r in rows)
    assert any(int(r['memory_hits']) for r in rows)
    assert all(r['dropped'] == '0' and None not in r for r in rows)
    print(f'PASS ROS A→B→C, no intermediate stop, sky, motion log {len(rows)} rows')


with tempfile.TemporaryDirectory() as folder:
    run(Path(folder))
