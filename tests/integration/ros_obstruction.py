"""Moving crossing, failed primary corridor, fallback, and cancellation over actual ROS topics."""
import json
import os
from pathlib import Path
import tempfile
import time

import numpy as np
import rclpy
from rclpy.executors import SingleThreadedExecutor
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Path as NavPath
from std_msgs.msg import Header, String
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py.point_cloud2 import create_cloud_xyz32
import yaml

from br_bringup.geometry import pose
from br_bringup.survey import node
from multi_robot_navigation.controllers.nav_controller import NavController
from multi_robot_navigation.scripts.nav_scheduler import NavScheduler
from multi_robot_navigation.scripts.perception import Perception
from multi_robot_navigation.topology.topology_graph_data import TopologyGraphData

assert os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE']=='LOCALHOST'
assert int(os.environ['ROS_DOMAIN_ID']) >= 100
ROOT=Path(__file__).resolve().parents[2]


def run(root):
    coords = dict(A=(-4.65,-4.65), B=(-2.55,-4.65), C=(-4.65,-3.7), D=(-2.55,-3.7))
    path = root/'graph.json'
    path.write_text(json.dumps(dict(
        nodes={k:node(pose([*xy,0.,0.,0.,0.])) for k,xy in coords.items()},
        edges=[{'from':a,'to':b,'cost':1.,'verified':True} for a,b in ('AB','AC','CD','DB')])))
    area = dict(team='red',footprint=[.35]*4,model=yaml.safe_load((ROOT/'field/arena_v4.yaml').read_text()),
                levels={'ground':{'bounds':[-5.5,-5.5,0,0]}})
    os.environ.update(BR_ARENA=json.dumps(area),BR_DEPTH_CLOUD='null',BR_OPERATIONS='[]',
                      BR_MOTION_LOG=str(root))
    rclpy.init(args=['--ros-args','-p','global_frame:=field','-p','omni:=true',
                     '-p','tf_timeout:=0.35','-p','cloud_guard:=true','-p','dense_cloud:=true',
                     '-r','/cmd_vel:=/br/preview/cmd_vel'])
    c=NavController()
    s=NavScheduler(TopologyGraphData(str(path),read_only=True))
    sensor=Perception()
    ex=SingleThreadedExecutor()
    for n in (s,c,sensor):
        ex.add_node(n)
    plans,results,cmds,done=[],[],[],[]
    c.create_subscription(NavPath,'/global_plan',plans.append,5)
    c.create_subscription(String,'/br/navigation_result',lambda m:results.append(json.loads(m.data)),10)
    s.create_subscription(Twist,'/br/preview/cmd_vel',lambda v:cmds.append((v.linear.x,v.linear.y)),5)
    s.create_subscription(String,'/navigation_complete',lambda m:done.append(m.data),1)
    lidar=s.create_publisher(PointCloud2,'/fastlio2/navigation_cloud',1)
    goal=c.create_publisher(String,'/nav_goal_name',1)
    cancel=c.create_publisher(String,'/nav_cancel',1)
    tf=TransformStamped()
    tf.header.frame_id,tf.child_frame_id='field','odom'
    tf.transform.rotation.w=1.
    for n in (c,s):
        n.tf_buffer.set_transform_static(tf,'test')
    tf.header.frame_id,tf.child_frame_id='odom','base_link'
    tf.transform.translation.x,tf.transform.translation.y=coords['A']
    last_scan=-1.

    def advance(seconds, lateral):
        nonlocal last_scan
        start=time.monotonic()
        while time.monotonic()-start<seconds:
            now=time.monotonic()
            tf.header.stamp=c.get_clock().now().to_msg()
            for n in (s,c):
                n.tf_buffer.set_transform(tf,'test')
            if now-last_scan >= .080:
                # No ground evidence here: no authority to leave the verified graph.
                y=lateral(now-start) if callable(lateral) else lateral
                hits=np.array([[1.,y+dy,.2] for dy in (-.1,0.,.1)],dtype=np.float32)
                lidar.publish(create_cloud_xyz32(Header(frame_id='body',stamp=tf.header.stamp),hits))
                last_scan=now
            ex.spin_once(timeout_sec=.005)

    try:
        advance(.55,1.5)
        assert goal.get_subscription_count() and c._cloud_fresh()
        goal.publish(String(data='B'))
        advance(.50,1.5)
        assert cmds[-1][0] > 0
        first=len(cmds)
        advance(1.55,lambda elapsed:1.5-2.*elapsed)
        assert any(xy==(0.,0.) for xy in cmds[first:]),'crossing did not trigger wait'
        advance(.85,-1.6)
        assert not results and not done and cmds[-1][0]>0 and not c._fault
        print('PASS crossing waits then resumes original path')
        first=len(cmds)
        advance(2.95,0.)
        assert [m['state'] for m in results]==['REPLAN'],(results,plans)
        assert len(plans)==2 and len(plans[1].poses)==4
        assert plans[-1].poses[1].pose.position.y==coords['C'][1]
        assert any(vy>0 for vx,vy in cmds[first:]) and not done
        print('PASS unknown floor blocks local diversion, acknowledged stop then verified A-C-D-B')
        cancel.publish(String(data='cancel'))
        advance(.45,-1.)
        assert not c.is_active and not s.is_navigating and cmds[-1]==(0.,0.) and not done
        print('PASS cancelling replacement route does not emit arrival')
    finally:
        ex.shutdown()
        for n in (sensor,s,c):
            n.destroy_node()
        rclpy.shutdown()


with tempfile.TemporaryDirectory() as tmp:
    run(Path(tmp))
