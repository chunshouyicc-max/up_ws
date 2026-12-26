#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
LosController 测试: 订阅 /nav_path。

逻辑:
    - 起点 = pose[0].position (收到时固定)
    - 终点 = pose[1].position
    - path_yaw = atan2(ty - y0, tx - x0)
    - 车实际位姿从 TF 实时读
    - 误差:
        err_x        沿路径剩余 [m]
        err_y        横向 [m], 左偏为正
        err_yaw      车头相对路径方向 [rad]

四种情况:
    ① 双死区: 车在起点, 车头沿 path_yaw
    ② err_yaw 出: 车在起点, 车头偏
    ③ err_y 出: 车不在连线上, 车头沿 path_yaw
    ④ 双出: 都不满足
"""

import math
import os
import sys

_THIS_DIR = os.path.dirname(os.path.abspath(__file__))
_PKG_ROOT = os.path.dirname(os.path.dirname(_THIS_DIR))
if _PKG_ROOT not in sys.path:
    sys.path.insert(0, _PKG_ROOT)

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Path
from tf2_ros import Buffer, TransformListener

from multi_robot_navigation.core.brake_core import XBrakeController
from multi_robot_navigation.core.los_core import LosController
from multi_robot_navigation.core.config_loader import load_yaml_config


def norm_angle(a):
    return math.atan2(math.sin(a), math.cos(a))


def quaternion_to_yaw(q):
    siny = 2.0 * (q.w * q.z + q.x * q.y)
    cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny, cosy)


class LosTest(Node):

    def __init__(self):
        super().__init__("los_test")

        cfg = load_yaml_config()
        los_cfg = cfg.get("controller", {})
        x_cfg = cfg.get("brake", {}).get("x", {})
        yaw_cfg = cfg.get("brake", {}).get("yaw", {})

        self.control_period = float(los_cfg.get("control_period", 0.05))

        x_ctrl = XBrakeController(
            a_brake=float(x_cfg.get("a_brake", 0.4)),
            v_max=float(x_cfg.get("v_max", 0.6)),
            tol=float(x_cfg.get("tol", 0.05)),
            arrive_n=int(x_cfg.get("arrive_n", 5)),
            slew_rate=float(x_cfg.get("slew_rate", 0.5)),
            dt=self.control_period,
        )

        self.los = LosController(
            x_ctrl=x_ctrl,
            los_k=float(los_cfg.get("los_k_steer", 1.5)),
            lookahead=float(los_cfg.get("los_lookahead", 1.0)),
            los_bias_max=math.radians(
                float(los_cfg.get("los_max_angle_deg", 45.0))),
            y_tol=float(los_cfg.get("los_y_tol", 0.08)),
            yaw_kp=float(los_cfg.get("los_k_track", 2.0)),
            omega_max=float(yaw_cfg.get("omega_max", 0.7)),
            slew_rate=float(yaw_cfg.get("slew_rate", 1.0)),
            v_lat_max=float(los_cfg.get("los_v_lat_max", 0.15)),
            e_cap_min=math.radians(
                float(los_cfg.get("los_e_cap_min_deg", 10.0))),
            dt=self.control_period,
            trend_damp=bool(los_cfg.get("los_trend_damp", True)),
            trend_thresh_deg=float(
                los_cfg.get("los_trend_thresh_deg", 6.0)),
            trend_grow_deg=float(los_cfg.get("los_trend_grow_deg", 0.2)),
            trend_grow_max=int(los_cfg.get("los_trend_grow_max", 8)),
            trend_damp_gain=float(los_cfg.get("los_trend_damp_gain", 0.3)),
            aligned_deg=float(los_cfg.get("los_aligned_deg", 4.0)),
        )

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.cmd_pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self.create_subscription(Path, "/nav_path", self.path_cb, 10)

        self.active = False
        self.cycle = 0

        # 路径参数 (收到 /nav_path 时固定)
        self.start_x = None
        self.start_y = None
        self.target_x = None
        self.target_y = None
        self.path_yaw = None

        self.create_timer(self.control_period, self.loop)

        self.get_logger().info(
            "🎯 LosTest 已启动 (订阅 /nav_path)\n"
            "  起点 = pose[0] (固定), 终点 = pose[1], path_yaw 自动算\n"
            "  四种情况:\n"
            "    ① 双死区: 车在起点, 车头沿 path_yaw\n"
            "    ② err_yaw 出: 车在起点, 车头偏\n"
            "    ③ err_y 出: 车不在连线上, 车头沿 path_yaw\n"
            "    ④ 双出: 都不满足"
        )

    def path_cb(self, msg: Path):
        if len(msg.poses) < 2:
            self.get_logger().error("❌ /nav_path 需要至少 2 个 pose")
            return

        # 起点 = pose[0], 终点 = pose[1]
        self.start_x = msg.poses[0].pose.position.x
        self.start_y = msg.poses[0].pose.position.y
        self.target_x = msg.poses[1].pose.position.x
        self.target_y = msg.poses[1].pose.position.y

        dx = self.target_x - self.start_x
        dy = self.target_y - self.start_y
        if abs(dx) < 1e-6 and abs(dy) < 1e-6:
            self.get_logger().error("❌ 起终点重合")
            return
        self.path_yaw = math.atan2(dy, dx)

        self.active = True
        self.los.reset()
        self.cycle = 0

        pose = self.get_pose()
        if pose is None:
            self.get_logger().warn("⚠️ TF 不可用")
            return
        x, y, current_yaw = pose

        # 初始误差
        dx_rem = self.target_x - x
        dy_rem = self.target_y - y
        cos_p = math.cos(self.path_yaw)
        sin_p = math.sin(self.path_yaw)
        err_x0 = dx_rem * cos_p + dy_rem * sin_p
        err_y0 = dx_rem * sin_p - dy_rem * cos_p     # 左偏为正
        err_yaw0 = norm_angle(self.path_yaw - current_yaw)

        yaw_tol = math.radians(2.0)
        y_ok = abs(err_y0) < self.los.y_tol
        yaw_ok = abs(err_yaw0) < yaw_tol
        if y_ok and yaw_ok:
            quadrant = "① 双死区"
        elif y_ok and not yaw_ok:
            quadrant = "② y在 yaw出"
        elif not y_ok and yaw_ok:
            quadrant = "③ y出 yaw在"
        else:
            quadrant = "④ 双出"

        self.get_logger().info(
            f"📥 起 ({self.start_x:+.2f}, {self.start_y:+.2f}) "
            f"终 ({self.target_x:+.2f}, {self.target_y:+.2f}) | "
            f"path_yaw {math.degrees(self.path_yaw):.1f}°\n"
            f"   车 ({x:+.2f}, {y:+.2f}, "
            f"{math.degrees(current_yaw):+.1f}°) | "
            f"初始: err_x={err_x0:+.3f}m "
            f"err_y={err_y0:+.3f}m "
            f"err_yaw={math.degrees(err_yaw0):+.1f}° | {quadrant}"
        )

    def get_pose(self):
        try:
            t = self.tf_buffer.lookup_transform(
                "map", "base_link", rclpy.time.Time())
        except Exception:
            return None
        p = t.transform.translation
        yaw = quaternion_to_yaw(t.transform.rotation)
        return p.x, p.y, yaw

    def loop(self):
        if not self.active or self.target_x is None:
            return

        self.cycle += 1
        pose = self.get_pose()
        if pose is None:
            return

        x, y, current_yaw = pose

        # 沿路径坐标系分解误差
        dx_rem = self.target_x - x
        dy_rem = self.target_y - y
        cos_p = math.cos(self.path_yaw)
        sin_p = math.sin(self.path_yaw)
        err_x = dx_rem * cos_p + dy_rem * sin_p
        err_y = dx_rem * sin_p - dy_rem * cos_p
        err_yaw = norm_angle(self.path_yaw - current_yaw)

        vx, wz, aligned, arrived = self.los.step(
            err_x, err_y, current_yaw, self.path_yaw)

        cmd = Twist()
        cmd.linear.x = float(vx)
        cmd.angular.z = float(wz)
        self.cmd_pub.publish(cmd)

        if self.cycle % 10 == 0:
            # 死区标记
            err_x_ok = "✅" if arrived else "❌"
            err_y_ok = "✅" if abs(err_y) < self.los.y_tol else "❌"
            err_yaw_ok = "✅" if aligned else "❌"

            self.get_logger().info(
                f"[{self.cycle:4d}] "
                f"err_x={err_x:+.3f}m{err_x_ok} "
                f"err_y={err_y:+.3f}m{err_y_ok} "
                f"err_yaw={math.degrees(err_yaw):+6.2f}°{err_yaw_ok} | "
                f"vx={vx:+.3f} wz={wz:+.3f}"
            )

        if arrived:
            self.cmd_pub.publish(Twist())
            self.get_logger().info(
                f"✅ LOS 完成 | "
                f"err_x={err_x:+.3f}m err_y={err_y:+.3f}m "
                f"err_yaw={math.degrees(err_yaw):+6.2f}° "
                f"| {self.cycle} 周期 "
                f"({self.cycle * self.control_period:.1f}s)"
            )
            self.active = False


def main():
    rclpy.init()
    node = LosTest()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.cmd_pub.publish(Twist())
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()