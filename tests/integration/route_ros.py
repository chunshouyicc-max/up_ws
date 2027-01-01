"""Real ROS transport and velocity preview, simulated robot. Never launch hardware."""

import math
import os
import signal
import subprocess
import tempfile
import time
from pathlib import Path
import numpy as np
import rclpy
from geometry_msgs.msg import TransformStamped, Twist
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py.point_cloud2 import create_cloud_xyz32
from std_msgs.msg import String, Header
from tf2_ros import TransformBroadcaster
from scipy.spatial.transform import Rotation
from field_run import fixture, height
from br_bringup.compile_field import compile_site, read
from br_bringup.geometry import extrinsics


def test(root):
    fixture(root)
    folder = compile_site(root, "school", "blue", 0.03)
    env = dict(os.environ, UP_WS=str(root), BR_TEAM="blue", BR_SITE="school")
    subprocess.run(
        ["python3", "-m", "br_bringup.compile_field", "approve"],
        env=env,
        check=True,
        input=folder.name + "\n1-2 2-3 3-4\nVERIFIED\n",
        text=True,
    )
    ib, _ = extrinsics(
        read(root / "field/robot.yaml"), read(root / "src/FASTLIO2_ROS2/fastlio2/config/lio.yaml")
    )
    rclpy.init()
    n = rclpy.create_node("br_route_test")
    tf = TransformBroadcaster(n)
    scan = n.create_publisher(PointCloud2, "/fastlio2/navigation_cloud", 1)
    state = []
    cmd = [Twist()]
    n.create_subscription(Twist, "/br/preview/cmd_vel", lambda m: cmd.__setitem__(0, m), 1)
    n.create_subscription(String, "/br/route_status", lambda m: state.append(m.data), 5)
    proc = subprocess.Popen(
        ["ros2", "run", "br_bringup", "route_preview", "1", "4", "school", "blue"],
        env=env,
        start_new_session=True,
    )
    x, y, h = 4.82, -4.8, math.pi / 2
    try:
        begin = last = time.monotonic()
        while time.monotonic() - begin < 75:
            assert proc.poll() is None
            dt = min(0.06, time.monotonic() - last)
            last = time.monotonic()
            msg = cmd[0]
            x += dt * (math.cos(h) * msg.linear.x - math.sin(h) * msg.linear.y)
            y += dt * (math.sin(h) * msg.linear.x + math.cos(h) * msg.linear.y)
            h += dt * msg.angular.z
            z = float(height(x)) if y > 1.9 else 0.0
            pitch = -0.407 if 0 < z < 0.6 else 0.0
            stamp = n.get_clock().now().to_msg()
            t = TransformStamped(
                header=Header(frame_id="field", stamp=stamp), child_frame_id="base_link"
            )
            t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = (
                x,
                y,
                z,
            )
            q = t.transform.rotation
            q.x, q.y, q.z, q.w = Rotation.from_euler("xyz", [0, pitch, h]).as_quat().tolist()
            tf.sendTransform(t)
            # Simulated high, distant return, outside the chassis sweep.
            scan.publish(
                create_cloud_xyz32(
                    Header(frame_id="body", stamp=stamp), [(ib @ [2.0, 0.0, 1.0, 1.0])[:3]]
                )
            )
            until = time.monotonic() + 0.025
            while time.monotonic() < until:
                rclpy.spin_once(n, timeout_sec=0.004)
            if state and state[-1].startswith(("完成", "锁停")):
                break
        assert state and state[-1] == "完成 4" and "2-3 up" in state, (state[-3:], x, y, z)
        assert math.hypot(x - 1.38, y - 2.23) < 0.016
        print("PASS ROS /br/preview/cmd_vel 1->2->3->4", x, y)
    finally:
        os.killpg(proc.pid, signal.SIGINT)
        proc.wait(timeout=8)
        n.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    assert (
        os.environ["ROS_AUTOMATIC_DISCOVERY_RANGE"] == "LOCALHOST"
        and int(os.environ["ROS_DOMAIN_ID"]) >= 100
    )
    with tempfile.TemporaryDirectory() as tmp:
        test(Path(tmp))
