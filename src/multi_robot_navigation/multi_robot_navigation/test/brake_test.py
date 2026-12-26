#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import os
import sys

_THIS_DIR = os.path.dirname(os.path.abspath(__file__))
_PKG_ROOT = os.path.dirname(os.path.dirname(_THIS_DIR))
if _PKG_ROOT not in sys.path:
    sys.path.insert(0, _PKG_ROOT)

import math

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener

from multi_robot_navigation.core.brake_core import (
    YawBrakeController,
    XBrakeController,
)
from multi_robot_navigation.core.config_loader import load_yaml_config


def norm_angle(a):
    return math.atan2(math.sin(a), math.cos(a))


def quaternion_to_yaw(q):
    siny = 2.0 * (q.w * q.z + q.x * q.y)
    cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny, cosy)


class BrakeTest(Node):

    def __init__(self):
        super().__init__("brake_test")

        cfg = load_yaml_config()
        yaw_cfg = cfg.get("brake", {}).get("yaw", {})
        x_cfg = cfg.get("brake", {}).get("x", {})
        ctrl_cfg = cfg.get("controller", {})

        self.control_period = float(ctrl_cfg.get("control_period", 0.05))

        self.yaw_ctrl = YawBrakeController(
            yaw_a_brake=float(yaw_cfg.get("yaw_a_brake", 0.5)),
            yaw_max=float(yaw_cfg.get("yaw_max", 0.7)),
            yaw_deadband=float(yaw_cfg.get("yaw_deadband", 2.0)),  # 度
            yaw_arrive_n=int(yaw_cfg.get("yaw_arrive_n", 5)),
            yaw_slew=float(yaw_cfg.get("yaw_slew", 1.0)),
            dt=self.control_period,
            yaw_wz_dead=float(yaw_cfg.get("yaw_wz_dead", 0.2)),
            yaw_vx_comp=float(yaw_cfg.get("yaw_vx_comp", 0.1)),
        )

        self.x_ctrl = XBrakeController(
            x_a_brake=float(x_cfg.get("x_a_brake", 0.4)),
            x_max=float(x_cfg.get("x_max", 0.6)),
            x_deadband=float(x_cfg.get("x_deadband", 0.05)),
            x_arrive_n=int(x_cfg.get("x_arrive_n", 5)),
            x_slew=float(x_cfg.get("x_slew", 0.5)),
            dt=self.control_period,
        )

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.cmd_pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self.create_subscription(String, "/test_goal", self.goal_cb, 10)

        self.mode = None
        self.target = None
        self.active = False
        self.cycle = 0

        self.create_timer(self.control_period, self.loop)

        self.get_logger().info(
            "🎯 BrakeTest 已启动\n"
            "  x:2.0  -> 目标 map 系 x=2.0 (需车头朝 +X)\n"
            "  yaw:90 -> 转到 map 系 90°"
        )

    def goal_cb(self, msg: String):
        s = msg.data.strip()

        if s.startswith("x:"):
            try:
                val = float(s[2:])
            except ValueError:
                self.get_logger().error(f"❌ 无法解析: {s}")
                return
            self.mode = "x"
            self.target = val
            self.x_ctrl.reset()
            self.cycle = 0
            self.active = True
            self.get_logger().info(f"📥 X 目标: {val:.3f}m")

        elif s.startswith("yaw:"):
            try:
                val = float(s[4:])
            except ValueError:
                self.get_logger().error(f"❌ 无法解析: {s}")
                return
            self.mode = "yaw"
            self.target = math.radians(val)
            self.yaw_ctrl.reset()
            self.cycle = 0
            self.active = True
            self.get_logger().info(f"📥 Yaw 目标: {val:.1f}°")

        else:
            self.get_logger().error(
                f"❌ 无效格式: {s} (应为 'x:2.0' 或 'yaw:90')")

    def get_pose(self):
        try:
            t = self.tf_buffer.lookup_transform(
                "map", "base_link", rclpy.time.Time())
        except Exception:
            return None
        p = t.transform.translation
        return p.x, p.y, quaternion_to_yaw(t.transform.rotation)

    def loop(self):
        if not self.active or self.mode is None:
            return

        self.cycle += 1
        pose = self.get_pose()
        if pose is None:
            return

        x, y, theta = pose

        # X 模式
        if self.mode == "x":
            err_x = self.target - x
            vx, arrived = self.x_ctrl.step(err_x)

            cmd = Twist()
            cmd.linear.x = float(vx)
            self.cmd_pub.publish(cmd)

            if self.cycle % 10 == 0:
                self.get_logger().info(
                    f"[{self.cycle:4d}] err_x={err_x:+.3f}m "
                    f"vx={vx:+.3f} arrived={arrived}"
                )

            if arrived:
                self.cmd_pub.publish(Twist())
                self.get_logger().info(
                    f"✅ X 完成 err_x={err_x:+.3f}m "
                    f"({self.cycle} 周期)"
                )
                self.active = False

        # Yaw 模式
        elif self.mode == "yaw":
            err_yaw = norm_angle(self.target - theta)
            wz, vx_comp, aligned = self.yaw_ctrl.step(err_yaw)

            cmd = Twist()
            cmd.linear.x = float(vx_comp)
            cmd.angular.z = float(wz)
            self.cmd_pub.publish(cmd)

            if self.cycle % 10 == 0:
                self.get_logger().info(
                    f"[{self.cycle:4d}] err_yaw={math.degrees(err_yaw):+.2f}° "
                    f"wz={wz:+.3f} vx_comp={vx_comp:+.2f} "
                    f"aligned={aligned}"
                )

            if aligned:
                self.cmd_pub.publish(Twist())
                self.get_logger().info(
                    f"✅ Yaw 完成 err_yaw={math.degrees(abs(err_yaw)):.2f}° "
                    f"({self.cycle} 周期)"
                )
                self.active = False


def main():
    rclpy.init()
    node = BrakeTest()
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