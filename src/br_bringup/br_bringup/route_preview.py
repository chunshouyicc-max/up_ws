"""Empty chassis preview only. Raw lidar is checked against the expected ramp profile."""

import sys
from pathlib import Path
import os
import math
import numpy as np
import rclpy
from rclpy.time import Time
from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy
from tf2_ros import Buffer, TransformListener, TransformException
from geometry_msgs.msg import Twist, PoseStamped
from nav_msgs.msg import Path as RoutePath
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import String
from multi_robot_navigation.core.cloud import xyz_array, clean, self_masks
from .geometry import extrinsics, xyzrpy
from .selector import matrix
from .compile_field import approved, read
from .mission_route import Follower, plan
from .terrain import HEADROOM, require


def main():
    root = Path(os.environ["UP_WS"])
    start, goal, site, team = sys.argv[1:5]
    data, build = approved(root, site, team)
    parts = plan(data, start, goal)
    with np.load(build / "layers.npz") as files:
        grids = {k[:-5]: files[k] for k in files if k.endswith("_free")}
    follow = Follower(data, grids, parts)
    robot = read(root / "field/robot.yaml")
    ib, _ = extrinsics(robot, read(root / "src/FASTLIO2_ROS2/fastlio2/config/lio.yaml"))
    masks = self_masks(robot.get("self_masks", {}).get("empty", []))
    rclpy.init()
    n = rclpy.create_node("br_route_preview")
    buffer = Buffer()
    listener = TransformListener(buffer, n)
    pub = n.create_publisher(Twist, "/br/preview/cmd_vel", 1)
    status = n.create_publisher(String, "/br/route_status", 1)
    path_pub = n.create_publisher(
        RoutePath,
        "/br/route_path",
        QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
    )
    route = RoutePath()
    route.header.frame_id = "field"
    route.header.stamp = n.get_clock().now().to_msg()
    for part in parts:
        for x, y, z, h in part["path"]:
            target = PoseStamped(header=route.header)
            target.pose.position.x, target.pose.position.y, target.pose.position.z = map(
                float, (x, y, z)
            )
            target.pose.orientation.z = math.sin(h / 2)
            target.pose.orientation.w = math.cos(h / 2)
            route.poses.append(target)
    path_pub.publish(route)
    last = None
    scan = None
    locked = False
    n.get_logger().info("预览路线 " + " → ".join([start] + [e["dst"] for e in parts]))

    def stop(reason):
        nonlocal locked
        locked = True
        pub.publish(Twist())
        status.publish(String(data=reason))
        n.get_logger().info(reason)

    def receive(msg):
        nonlocal scan
        try:
            require(msg.header.frame_id == "body", "点云坐标系错误")
            points = clean(xyz_array(msg), np.linalg.inv(ib), masks=masks)
            require(len(points) > 0, "无有效点云")
            scan = (Time.from_msg(msg.header.stamp).nanoseconds, points)
        except ValueError as exc:
            stop(str(exc))

    def tick():
        nonlocal last
        if locked:
            pub.publish(Twist())
            return
        try:
            tf = buffer.lookup_transform("field", "base_link", Time())
            ns = Time.from_msg(tf.header.stamp).nanoseconds
            now = n.get_clock().now().nanoseconds
            require(
                scan is not None
                and -0.05 <= (now - ns) / 1e9 < 0.35
                and -0.05 <= (now - scan[0]) / 1e9 < 0.35
                and abs(ns - scan[0]) <= 150000000,
                "TF 或点云过期",
            )
            m = matrix(tf.transform.translation, tf.transform.rotation)
            x, y, z, r, p, h = xyzrpy(m)
            cur = np.array([x, y, z, h])
            if last is None:
                origin = data["nodes"][start]["pose"]
                if (
                    math.dist(cur[:3], origin[:3]) > 0.08
                    or abs(math.remainder(h - origin[3], math.tau)) > 0.12
                ):
                    pub.publish(Twist())
                    n.get_logger().warn("等待已核验起点位置及朝向", throttle_duration_sec=2.0)
                    return
            else:
                require(
                    ns >= last[0]
                    and math.dist(cur[:3], last[1][:3]) < 0.12
                    and abs(math.remainder(h - last[1][3], math.tau)) < 0.20,
                    "定位跳变",
                )
            last = ns, cur
            points = scan[1]
            edge = follow.parts[0]

            if edge["kind"] == "up":
                from scipy.spatial import cKDTree

                line = np.asarray(edge["path"])
                world = points @ m[:3, :3].T + m[:3, 3]
                dist, index = cKDTree(line[:, :2]).query(world[:, :2])
                floor = np.where(dist < 0.43, line[index, 2] - z, 0.0)
                height = world[:, 2] - z - floor
            else:
                height = points[:, 2]
            obstacles = points[((height > 0.04) & (height <= HEADROOM)) | (height < -0.08), :2]
            cmd = follow.step(cur, ns / 1e9, obstacles, p, r)
            if not follow.parts:
                stop("完成 " + goal)
                return
            msg = Twist()
            msg.linear.x, msg.linear.y, msg.angular.z = map(float, cmd)
            pub.publish(msg)
            status.publish(String(data=edge["id"] + " " + edge["kind"]))
        except (ValueError, TransformException) as exc:
            if last is not None:
                stop("锁停 " + str(exc))
            else:
                pub.publish(Twist())
                n.get_logger().warn(str(exc), throttle_duration_sec=2.0)

    n.create_subscription(
        PointCloud2, "/fastlio2/navigation_cloud", receive, qos_profile_sensor_data
    )
    n.create_subscription(String, "/nav_cancel", lambda _: stop("已取消"), 1)
    n.create_timer(0.05, tick)
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        n.destroy_node()
        rclpy.try_shutdown()
