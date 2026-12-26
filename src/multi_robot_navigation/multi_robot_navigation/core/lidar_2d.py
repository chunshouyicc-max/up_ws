#!/usr/bin/env python3
# -*- coding: utf-8 -*-


from typing import List, Optional

import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import String

import sensor_msgs_py.point_cloud2 as pc2

from multi_robot_navigation.core.config_loader import load_yaml_config
from multi_robot_navigation.utils.geometry_utils import load_obstacle_boxes


# 前方框 y 均值死区 [m]: |mean_y| 小于它视为正前方
FRONT_Y_DEADBAND = 0.05


def _read_xyz_numpy(msg: PointCloud2) -> np.ndarray:

    it = pc2.read_points(
        msg, field_names=("x", "y", "z"), skip_nans=True
    )
    arr = np.fromiter(
        (v for p in it for v in p), dtype=np.float64, count=-1
    )
    if arr.size % 3 != 0:
        arr = arr[: arr.size - (arr.size % 3)]
    return arr.reshape(-1, 3)


class Lidar2DNode(Node):

    def __init__(self) -> None:
        super().__init__("lidar_2d")

        cfg = load_yaml_config()
        avd = cfg.get("AvoidController", {})

        self.input_topic = str(
            avd.get("lidar_input_topic", "/rslidar_points"))
        self.output_topic = str(
            avd.get("lidar_output_topic", "/obstacle_state"))

        boxes = load_obstacle_boxes(cfg)
        self.front_box = boxes["front"]
        self.left_box = boxes["left"]
        self.right_box = boxes["right"]

        # 前方框
        self.x_min_points = self.front_box["min_points"]
        self.x_x_min = self.front_box["x_min"]
        self.x_x_max = self.front_box["x_max"]
        self.x_y_min = self.front_box["y_min"]
        self.x_y_max = self.front_box["y_max"]
        self.x_z_min = self.front_box["z_min"]
        self.x_z_max = self.front_box["z_max"]

        # 侧向框（左右对称，用 left_box 做掩码，right 由 y 取反）
        self.y_min_points = self.left_box["min_points"]
        self.y_x_min = self.left_box["x_min"]
        self.y_x_max = self.left_box["x_max"]
        self.y_y_min = self.left_box["y_min"]
        self.y_y_max = self.left_box["y_max"]
        self.y_z_min = self.left_box["z_min"]
        self.y_z_max = self.left_box["z_max"]

        # ---------- 发布订阅 ----------
        self.pub = self.create_publisher(String, self.output_topic, 10)
        self.sub = self.create_subscription(
            PointCloud2, self.input_topic, self.cloud_cb, 10
        )

        self._last_state = None

        self.get_logger().info(
            f"📡 lidar_2d 已启动: {self.input_topic} -> {self.output_topic}"
        )

    # ------------------------------------------------------------------
    def cloud_cb(self, msg: PointCloud2) -> None:
        arr = _read_xyz_numpy(msg)
        if arr.size == 0:
            self.pub.publish(String(data=""))
            return

        x = arr[:, 0]
        y = arr[:, 1]
        z = arr[:, 2]

        # ---------- 前方框掩码 ----------
        front_mask = (
            (x > self.x_x_min) & (x < self.x_x_max)
            & (y > self.x_y_min) & (y < self.x_y_max)
            & (z > self.x_z_min) & (z < self.x_z_max)
        )
        front_count = int(np.count_nonzero(front_mask))

        # ---------- 前方框 y 均值 + x 均值 ----------
        front_mean_y: Optional[float] = None
        front_mean_x: Optional[float] = None
        if front_count > 0:
            front_mean_y = float(np.mean(y[front_mask]))
            front_mean_x = float(np.mean(x[front_mask]))

        # ---------- 侧向框掩码 ----------
        side_xz = (
            (x > self.y_x_min) & (x < self.y_x_max)
            & (z > self.y_z_min) & (z < self.y_z_max)
        )
        side_only = side_xz & ~front_mask

        left_mask = side_only & (y > self.y_y_min) & (y < self.y_y_max)
        right_mask = side_only & (y > -self.y_y_max) & (y < -self.y_y_min)

        left_count = int(np.count_nonzero(left_mask))
        right_count = int(np.count_nonzero(right_mask))

        # ---------- 判定 + 拼字符串 ----------
        parts: List[str] = []

        if front_count >= self.x_min_points:
            if front_mean_y is not None and front_mean_y >= FRONT_Y_DEADBAND:
                parts.append(f"l_front:{front_mean_x:.2f}")
            else:
                parts.append(f"r_front:{front_mean_x:.2f}")

        if left_count >= self.y_min_points:
            parts.append("left")
        if right_count >= self.y_min_points:
            parts.append("right")

        state = ",".join(parts)
        self.pub.publish(String(data=state))

        if state != self._last_state:
            self._last_state = state


def main(args=None) -> None:
    rclpy.init(args=args)
    node = Lidar2DNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()