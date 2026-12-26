#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
仿真机器人模拟器（无 UI）

- 订阅 /cmd_vel 积分运动，发布 map->base_link 与 /sim_loc
- 订阅 /sim_set_pose 直接设置位姿
- 订阅 /goal_pose 生成障碍物，订阅 /clear_obstacle 清空
- 发布 /map_obstacle_cloud、/obstacle_cloud、/rslidar_points
- 发布 base_link->rslidar 静态 TF

真实机器人运行时不要启动本节点。
"""

import math
from typing import List, Sequence, Tuple

import numpy as np
import rclpy
from rclpy.node import Node

from geometry_msgs.msg import PoseStamped, TransformStamped, Twist
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Header, String

import sensor_msgs_py.point_cloud2 as pc2
import tf2_ros
import tf_transformations as tf_trans

Point3 = Tuple[float, float, float]


class Simulator(Node):
    MAP_FRAME = "map"
    BASE_FRAME = "base_link"
    LIDAR_FRAME = "rslidar"

    # base_link -> rslidar 静态 TF (硬编码)
    BASE2LIDAR = (0.34021, 0.0, 0.167)

    def __init__(self):
        super().__init__("simulator")

        # 位姿与速度
        self.x = self.y = self.z = 0.0
        self.roll = self.pitch = self.yaw = 0.0
        self.vx = self.vy = self.vtheta = 0.0
        self.last_time = self.get_clock().now()

        # 障碍物
        self.obstacle_list: List[List[Point3]] = []
        self._load_config()

        # 发布者
        self.pose_pub = self.create_publisher(PoseStamped, "/sim_loc", 10)
        self.map_cloud_pub = self.create_publisher(PointCloud2, "/map_obstacle_cloud", 10)
        self.obstacle_cloud_pub = self.create_publisher(PointCloud2, "/obstacle_cloud", 10)
        self.obstacle_lidar_pub = self.create_publisher(PointCloud2, "/rslidar_points", 10)

        # 订阅者
        self.create_subscription(Twist, "/cmd_vel", self._cb_cmd_vel, 10)
        self.create_subscription(PoseStamped, "/sim_set_pose", self._cb_set_pose, 10)
        self.create_subscription(PoseStamped, "/goal_pose", self._cb_goal_pose, 10)
        self.create_subscription(String, "/clear_obstacle", self._cb_clear, 10)

        # TF
        self.tf_broadcaster = tf2_ros.TransformBroadcaster(self)
        self.static_tf_broadcaster = tf2_ros.StaticTransformBroadcaster(self)
        self._publish_lidar_static_tf()

        # 定时器
        self.create_timer(0.02, self._update)
        self.create_timer(0.1, self._publish_obstacle)

        self.get_logger().info("Simulator 已启动")

    # ------------------------------------------------------------------
    # 配置
    # ------------------------------------------------------------------
    def _load_config(self):
        self.LENGTH, self.WIDTH, self.HEIGHT = 0.5, 0.2, 0.6
        self.RESOLUTION = 0.05
        self.MAX_OBSTACLE = 80

    # ------------------------------------------------------------------
    # 回调
    # ------------------------------------------------------------------
    def _cb_cmd_vel(self, msg: Twist):
        self.vx = msg.linear.x
        self.vy = msg.linear.y
        self.vtheta = msg.angular.z

    def _cb_set_pose(self, msg: PoseStamped):
        self.x = msg.pose.position.x
        self.y = msg.pose.position.y
        self.z = msg.pose.position.z
        self.roll, self.pitch, self.yaw = tf_trans.euler_from_quaternion([
            msg.pose.orientation.x, msg.pose.orientation.y,
            msg.pose.orientation.z, msg.pose.orientation.w,
        ])
        self.vx = self.vy = self.vtheta = 0.0
        self.last_time = self.get_clock().now()
        self.get_logger().info(
            f"设置位姿 x={self.x:.2f} y={self.y:.2f} z={self.z:.2f}"
        )

    def _cb_goal_pose(self, msg: PoseStamped):
        if len(self.obstacle_list) >= self.MAX_OBSTACLE:
            self.get_logger().warn("障碍物数量达上限")
            return
        yaw = tf_trans.euler_from_quaternion([
            msg.pose.orientation.x, msg.pose.orientation.y,
            msg.pose.orientation.z, msg.pose.orientation.w,
        ])[2]
        pts = self._generate_cuboid(msg.pose.position.x, msg.pose.position.y, yaw)
        self.obstacle_list.append(pts)
        self.get_logger().info(f"添加障碍物 {len(self.obstacle_list)}/{self.MAX_OBSTACLE}")

    def _cb_clear(self, _msg):
        self.obstacle_list.clear()
        self.get_logger().info("障碍物已清空")

    # ------------------------------------------------------------------
    # 运动学更新
    # ------------------------------------------------------------------
    def _update(self):
        if not rclpy.ok():
            return

        now = self.get_clock().now()
        dt = min((now - self.last_time).nanoseconds / 1e9, 0.1)
        self.last_time = now

        if abs(self.vx) > 1e-3 or abs(self.vy) > 1e-3 or abs(self.vtheta) > 1e-3:
            c, s = math.cos(self.yaw), math.sin(self.yaw)
            dx = self.vx * dt
            dy = self.vy * dt
            self.x += dx * c - dy * s
            self.y += dx * s + dy * c
            self.yaw = math.atan2(
                math.sin(self.yaw + self.vtheta * dt),
                math.cos(self.yaw + self.vtheta * dt),
            )

        q = tf_trans.quaternion_from_euler(self.roll, self.pitch, self.yaw)

        t = TransformStamped()
        t.header.stamp = now.to_msg()
        t.header.frame_id = self.MAP_FRAME
        t.child_frame_id = self.BASE_FRAME
        t.transform.translation.x = self.x
        t.transform.translation.y = self.y
        t.transform.translation.z = self.z
        t.transform.rotation.x, t.transform.rotation.y = q[0], q[1]
        t.transform.rotation.z, t.transform.rotation.w = q[2], q[3]
        self.tf_broadcaster.sendTransform(t)

        p = PoseStamped()
        p.header.stamp = now.to_msg()
        p.header.frame_id = self.MAP_FRAME
        p.pose.position.x = self.x
        p.pose.position.y = self.y
        p.pose.position.z = self.z
        p.pose.orientation.x, p.pose.orientation.y = q[0], q[1]
        p.pose.orientation.z, p.pose.orientation.w = q[2], q[3]
        self.pose_pub.publish(p)

    # ------------------------------------------------------------------
    # 障碍物点云
    # ------------------------------------------------------------------
    def _publish_obstacle(self):
        if not rclpy.ok():
            return

        stamp = self.get_clock().now().to_msg()
        map_pts = [p for obs in self.obstacle_list for p in obs]

        q = tf_trans.quaternion_from_euler(self.roll, self.pitch, self.yaw)
        pose = PoseStamped()
        pose.header.frame_id = self.MAP_FRAME
        pose.header.stamp = stamp
        pose.pose.position.x = self.x
        pose.pose.position.y = self.y
        pose.pose.position.z = self.z
        pose.pose.orientation.x, pose.pose.orientation.y = q[0], q[1]
        pose.pose.orientation.z, pose.pose.orientation.w = q[2], q[3]

        self._publish_cloud(self.map_cloud_pub, self.MAP_FRAME, map_pts)

        base_pts = self._map_to_base(map_pts, pose)
        self._publish_cloud(self.obstacle_cloud_pub, self.BASE_FRAME, base_pts)

        bx, by, bz = self.BASE2LIDAR
        lidar_pts = [(x - bx, y - by, z - bz) for x, y, z in base_pts]
        self._publish_cloud(self.obstacle_lidar_pub, self.LIDAR_FRAME, lidar_pts)

    def _generate_cuboid(self, cx: float, cy: float, yaw: float) -> List[Point3]:
        hl, hw, hh = self.LENGTH / 2, self.WIDTH / 2, self.HEIGHT / 2
        r = self.RESOLUTION
        c, s = math.cos(yaw), math.sin(yaw)
        pts = []
        x = -hl
        while x <= hl + 1e-9:
            y = -hw
            while y <= hw + 1e-9:
                z = -hh
                while z <= hh + 1e-9:
                    pts.append((c * x - s * y + cx, s * x + c * y + cy, z))
                    z += r
                y += r
            x += r
        return pts

    @staticmethod
    def _map_to_base(points: Sequence[Point3], pose: PoseStamped) -> List[Point3]:
        q = pose.pose.orientation
        tr = pose.pose.position
        T = tf_trans.quaternion_matrix([q.x, q.y, q.z, q.w])
        T[0, 3], T[1, 3], T[2, 3] = tr.x, tr.y, tr.z
        T_inv = np.linalg.inv(T)
        out = []
        for x, y, z in points:
            p = T_inv @ np.array([x, y, z, 1.0])
            out.append((p[0], p[1], p[2]))
        return out

    def _publish_cloud(self, pub, frame_id: str, points: Sequence[Point3]):
        h = Header()
        h.stamp = self.get_clock().now().to_msg()
        h.frame_id = frame_id
        pub.publish(pc2.create_cloud_xyz32(h, points))

    def _publish_lidar_static_tf(self):
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = self.BASE_FRAME
        t.child_frame_id = self.LIDAR_FRAME
        t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = self.BASE2LIDAR
        t.transform.rotation.w = 1.0
        self.static_tf_broadcaster.sendTransform(t)


def main(args=None):
    rclpy.init(args=args)
    node = Simulator()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()