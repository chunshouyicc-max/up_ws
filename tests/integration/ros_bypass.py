"""ROS integration: dense XYZ -> classification -> guarded detour -> original goal."""
import os
import csv
import json
import time
import tempfile
from pathlib import Path

import numpy as np
import yaml
import rclpy
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import OccupancyGrid, Path as NavPath
from rclpy.executors import SingleThreadedExecutor
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py.point_cloud2 import create_cloud_xyz32
from std_msgs.msg import Header, String

from br_bringup.geometry import pose
from br_bringup.survey import node
from multi_robot_navigation.controllers.nav_controller import NavController
from multi_robot_navigation.scripts.nav_scheduler import NavScheduler
from multi_robot_navigation.scripts.perception import Perception
from multi_robot_navigation.topology.topology_graph_data import TopologyGraphData

assert os.environ.get('ROS_AUTOMATIC_DISCOVERY_RANGE') == 'LOCALHOST'
assert int(os.environ.get('ROS_DOMAIN_ID','0')) >= 100
ROOT = Path(__file__).resolve().parents[2]


def run(tmp):
    start = np.array([-4.75,-4.66])
    goal = np.array([-2.50,-4.66])
    position = start.copy()
    area = dict(team='red', footprint=[.35]*4, model=yaml.safe_load((ROOT/'field/arena_v4.yaml').read_text()),
                levels={'ground': {'bounds':[-5.5,-5.5,0.,5.5]}})
    topology = dict(nodes={'A':node(pose([*start,0,0,0,0])), 'B':node(pose([*goal,0,0,0,0]))},
                    edges=[dict(cost=2.25,verified=True,**{'from':'A','to':'B'})])
    (tmp/'topo.json').write_text(json.dumps(topology))
    os.environ.update(BR_ARENA=json.dumps(area),BR_MOTION_LOG=str(tmp),BR_OPERATIONS='[]',
                      BR_DEPTH_CLOUD='null')
    rclpy.init(args=['--ros-args','-p','global_frame:=field','-p','omni:=true',
                     '-p','tf_timeout:=0.35','-p','cloud_guard:=true','-p','dense_cloud:=true',
                     '-r','/cmd_vel:=/br/preview/cmd_vel'])
    controller = NavController()
    scheduler = NavScheduler(TopologyGraphData(str(tmp/'topo.json'),read_only=True))
    sensor = Perception()
    ex = SingleThreadedExecutor()
    for n in (controller,scheduler,sensor):
        ex.add_node(n)
    speeds, done, local, maps, result = [], [], [], [], []
    scheduler.create_subscription(Twist,'/br/preview/cmd_vel',
                                  lambda m:speeds.append((m.linear.x,m.linear.y,m.angular.z)),1)
    controller.create_subscription(String,'/navigation_complete',lambda m:done.append(m.data),10)
    controller.create_subscription(String,'/br/navigation_result',lambda m:result.append(json.loads(m.data)),10)
    scheduler.create_subscription(NavPath,'/br/local_plan',lambda m:local.append(len(m.poses)),1)
    scheduler.create_subscription(OccupancyGrid,'/br/local_costmap',lambda m:maps.append(
        (m.header.frame_id,min(m.data),max(m.data))),1)
    intent = controller.create_publisher(String,'/nav_goal_name',1)
    cloud = controller.create_publisher(PointCloud2,'/fastlio2/navigation_cloud',1)
    ground = np.mgrid[-3.:3.:.10,-3.:3.:.10].reshape(2,-1).T
    block = np.mgrid[-.175:.176:.05,-.175:.176:.05].reshape(2,-1).T+[-3.60,-4.66]
    tf = TransformStamped()
    tf.header.frame_id, tf.child_frame_id = 'field','odom'
    tf.transform.rotation.w = 1.
    for n in (scheduler,controller):
        n.tf_buffer.set_transform_static(tf,'test')
    tf.header.frame_id, tf.child_frame_id = 'odom','base_link'
    sent = False
    maximum = 0.
    deadline = time.monotonic()+32
    last = time.monotonic()
    next_scan = last
    try:
        while time.monotonic() < deadline and not (done and result):
            now = time.monotonic()
            if speeds:
                vx,vy,w = speeds[-1]
                assert abs(w) < .001
                position += np.array((vx,vy))*(now-last)
            last = now
            maximum = max(maximum,abs(position[1]-start[1]))
            tf.header.stamp = controller.get_clock().now().to_msg()
            tf.transform.translation.x,tf.transform.translation.y = map(float,position)
            for n in (scheduler,controller):
                n.tf_buffer.set_transform(tf,'test')
            assert controller.pilot.arena.valid((*position,0.,0.))
            assert not controller.pilot.arena.foot.hit(block-position)
            if now >= next_scan:
                xyz = np.vstack((np.column_stack((ground,np.zeros(len(ground)))),
                                 np.column_stack((block-position,np.full(len(block),.20)))))
                cloud.publish(create_cloud_xyz32(Header(frame_id='body',stamp=tf.header.stamp),
                                                xyz.astype('f4')))
                next_scan = now+.08
            if (not sent and controller._cloud_fresh() and intent.get_subscription_count()
                    and scheduler.nav_path_pub.get_subscription_count()):
                intent.publish(String(data='B'))
                sent = True
            while time.monotonic()<now+.02:
                ex.spin_once(timeout_sec=.003)
            assert not controller._fault,(position,controller.pilot.state,result)
        assert done==['B'] and result[-1]['state']=='ARRIVED', (position,done,result)
        assert speeds[-1] == (0.,0.,0.) and np.linalg.norm(position-goal)<.02
        assert maximum>.55 and max(local)>2 and ('field',-1,100) in maps
    finally:
        ex.shutdown()
        for n in (controller,scheduler,sensor):
            n.destroy_node()
        rclpy.shutdown()
    with next(tmp.glob('motion-*.csv')).open() as f:
        rows = list(csv.DictReader(f))
    states = [row['state'] for row in rows]
    assert 'DETOUR' in states and 'REJOIN' in states and states.count('ARRIVED')==1
    print(f'PASS ROS dense cloud, grid, detour, rejoin original B, max offset {maximum:.3f} m, '
          f'final {np.linalg.norm(position-goal):.4f} m')


with tempfile.TemporaryDirectory() as folder:
    run(Path(folder))
