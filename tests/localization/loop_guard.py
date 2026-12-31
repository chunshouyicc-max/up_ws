"""Exercise the installed PGO with ambiguous views, then a legitimate revisit."""
import os
from pathlib import Path
import signal
import subprocess
import time

import numpy as np
import rclpy
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from nav_msgs.msg import Odometry
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import PointCloud2, PointField
from sensor_msgs_py.point_cloud2 import create_cloud
from std_msgs.msg import Header
from tf2_msgs.msg import TFMessage
from visualization_msgs.msg import MarkerArray


def exercise_guard(long_route):
    assert os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] == 'LOCALHOST'
    assert int(os.environ['ROS_DOMAIN_ID']) >= 100
    rclpy.init()
    node = rclpy.create_node('test_loop_guard')
    cloud = node.create_publisher(PointCloud2, '/fastlio2/body_cloud', 10)
    odom = node.create_publisher(Odometry, '/fastlio2/lio_odom', 10)
    poses = {}
    edges = []

    def receive(msg):
        for tf in msg.transforms:
            if tf.header.frame_id == 'map' and tf.child_frame_id == 'odom':
                tr, q = tf.transform.translation, tf.transform.rotation
                poses[tf.header.stamp.sec] = np.array([tr.x, tr.y, tr.z, q.x, q.y, q.z, q.w])

    node.create_subscription(TFMessage, '/tf', receive, 64)
    node.create_subscription(MarkerArray, '/pgo/loop_markers', edges.append, 10)
    fields = [PointField(name=name, offset=i*4, datatype=7, count=1)
              for i, name in enumerate(['x', 'y', 'z', 'intensity'])]
    command = [str(Path(get_package_prefix('pgo'))/'lib/pgo/pgo_node'), '--ros-args',
               '-p', 'process_on_input:=true', '-p', 'config_path:=' +
               str(Path(get_package_share_directory('pgo'))/'config/pgo.yaml')]
    proc = subprocess.Popen(command)

    def wait_for(condition):
        deadline = time.monotonic() + 5
        while not condition():
            assert proc.poll() is None and time.monotonic() < deadline
            rclpy.spin_once(node, timeout_sec=.02)

    def send(sec, pos, points):
        msg = Odometry()
        msg.header.stamp.sec = sec
        msg.header.frame_id = 'odom'
        msg.child_frame_id = 'body'
        msg.pose.pose.orientation.w = 1.
        msg.pose.pose.position.x, msg.pose.pose.position.y = map(float, pos[:2])
        xyz = (points - pos + rng.normal(0, .001, points.shape)).astype('f4')
        odom.publish(msg)
        cloud.publish(create_cloud(Header(stamp=msg.header.stamp, frame_id='body'), fields,
                                   np.column_stack([xyz, np.ones(len(xyz), dtype='f4')])))
        wait_for(lambda: sec in poses)

    try:
        wait_for(lambda: cloud.get_subscription_count() and odom.get_subscription_count()
                 and node.count_publishers('/tf') and node.count_publishers('/pgo/loop_markers'))
        rng = np.random.default_rng(2027)
        world = np.array([(x, y, z) for x in range(-8, 9, 2) for y in range(-6, 7, 2)
                          for z in [-1, 1, 3]], dtype=float)
        world += rng.uniform(-.09, .09, world.shape)
        if long_route:
            # A small rotation around the current sensor can pull distant keys
            # beyond the map correction limit. The next constraint must still work.
            for i in range(20):
                a = i * np.pi / 10
                pos = np.array([32*(np.cos(a)-1), 32*np.sin(a), 0.])
                send(100 + i*6, pos, world + pos)
            send(220, np.zeros(3), Rotation.from_euler('z', 1.9, degrees=True).apply(world))
            np.testing.assert_allclose(poses[220], [0, 0, 0, 0, 0, 0, 1], atol=1e-6)
            send(221, np.array([.6, 0., 0.]), world+[.03, 0, 0])
            wait_for(lambda: edges)
            assert edges[-1].markers[-1].header.stamp.sec == 221
            assert len(edges[-1].markers[-1].points) == 2
            assert -.04 < poses[221][0] < -.01, poses[221]
            print('PASS rejected large historical correction and recovered on next loop')
            return
        for i in range(12):
            a = i * np.pi / 6
            send(100 + i*6, np.array([2.4*(np.cos(a)-1), 2.4*np.sin(a), 0.]), world)
        partial = world.copy()
        partial[:150, 1] += .32 * rng.choice([-1, 1], 150)
        # The first key remains the closest one. Keep successive queries inside the
        # cooldown so mistakenly recording any rejection also fails the test.
        for i, scan in enumerate([world+[.72, 0, 0],
                                  Rotation.from_euler('z', 4, degrees=True).apply(world),
                                  partial, world[:10]]):
            send(172+i, np.array([.32*(-1)**i, 0., 0.]), scan)
            np.testing.assert_allclose(poses[172+i], [0, 0, 0, 0, 0, 0, 1], atol=1e-6)
        send(176, np.array([.32, 0., 0.]), world+[.03, 0, 0])
        wait_for(lambda: edges)
        assert len(edges[-1].markers[-1].points) == 2
        assert edges[-1].markers[-1].header.stamp.sec == 176
        assert -.04 < poses[176][0] < -.01, poses[176]
        print('PASS rejected translation, rotation, low support and sparse returns; accepted 3 cm revisit')
    finally:
        if proc.poll() is None:
            proc.send_signal(signal.SIGINT)
        proc.wait(timeout=10)
        node.destroy_node()
        rclpy.try_shutdown()


def test_loop_guard():
    exercise_guard(False)
    exercise_guard(True)


if __name__ == '__main__':
    test_loop_guard()
