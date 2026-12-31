"""Check that short scans warm up once and normal scan cadence is preserved."""
import os
from pathlib import Path
import signal
import subprocess
import time

import rclpy
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from livox_ros_driver2.msg import CustomMsg, CustomPoint
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu


def run_case(config, period_ms, seed_count, bad_scan=None):
    node = rclpy.create_node('check_seed')
    lidar = node.create_publisher(CustomMsg, '/livox/lidar', 10)
    imu = node.create_publisher(Imu, '/livox/imu', 100)
    received = []

    def collect(odom):
        stamp = odom.header.stamp
        received.append(stamp.sec*10**9 + stamp.nanosec)

    node.create_subscription(Odometry, '/fastlio2/lio_odom', collect, 50)
    proc = subprocess.Popen([str(Path(get_package_prefix('fastlio2'))/'lib/fastlio2/lio_node'),
                             '--ros-args', '-r', '__ns:=/fastlio2', '-p', 'process_on_input:=true',
                             '-p', 'config_path:=' + str(Path(get_package_share_directory('fastlio2'))/'config'/config)])
    try:
        deadline = time.monotonic() + 6
        while not (lidar.get_subscription_count() and imu.get_subscription_count()
                   and node.count_publishers('/fastlio2/lio_odom')):
            assert time.monotonic() < deadline and proc.poll() is None
            rclpy.spin_once(node, timeout_sec=.02)
        # Allow DDS matching to complete on the receiving side, then feed both
        # sensors in acquisition order with a stationary IMU lead-in.
        time.sleep(.6)
        acc = Imu()
        acc.linear_acceleration.z = 1.
        points = [CustomPoint(x=2., y=(i%23-11)*.12, z=(i//23-11)*.12,
                              offset_time=i*(period_ms-1)*2000) for i in range(501)]
        packet = CustomMsg(points=points, point_num=len(points))
        for ms in range(0, 850, 5):
            acc.header.stamp = rclpy.time.Time(nanoseconds=(1000+ms)*10**6).to_msg()
            imu.publish(acc)
            if 150 <= ms < 150+6*period_ms and (ms-150)%period_ms < 5:
                i = (ms-150)//period_ms
                packet.header.stamp = rclpy.time.Time(nanoseconds=(1150+i*period_ms)*10**6).to_msg()
                if i == bad_scan:
                    # The entire wall moved out of nearest-neighbor range.
                    for point in packet.points:
                        point.x = 20.
                lidar.publish(packet)
                if i == bad_scan:
                    for point in packet.points:
                        point.x = 2.
            rclpy.spin_once(node, timeout_sec=.005)
        until = time.monotonic()+1.
        while time.monotonic()<until:
            rclpy.spin_once(node, timeout_sec=.02)
        expected = [(1150+(i+1)*period_ms-1)*10**6 for i in range(seed_count, 6) if i != bad_scan]
        assert len(received)==len(expected) and all(abs(a-b)<1000 for a,b in zip(received,expected)), (received,expected)
        print('PASS', config, period_ms, 'ms scans, seed packets', seed_count, 'invalid scan', bad_scan)
    finally:
        if proc.poll() is None:
            proc.send_signal(signal.SIGINT)
        proc.wait(timeout=10)
        node.destroy_node()


if __name__ == '__main__':
    assert os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE']=='LOCALHOST' and int(os.environ['ROS_DOMAIN_ID'])>=100
    rclpy.init()
    try:
        run_case('mid360_03_seed.yaml', 33, 3, bad_scan=4)
        run_case('mid360_03_seed.yaml', 33, 3)
        run_case('mid360_03_seed.yaml', 100, 1)
        run_case('mid360_03_single.yaml', 33, 1)
    finally:
        rclpy.try_shutdown()
