"""Quaternion helpers and obstacle box definitions for planar navigation."""

import math
from typing import Dict

from geometry_msgs.msg import Quaternion


def quaternion_to_yaw(quaternion: Quaternion) -> float:
    """Extract the yaw angle (rotation about Z) from a quaternion."""
    siny_cosp = 2.0 * (
        quaternion.w * quaternion.z + quaternion.x * quaternion.y
    )
    cosy_cosp = 1.0 - 2.0 * (
        quaternion.y * quaternion.y + quaternion.z * quaternion.z
    )
    return math.atan2(siny_cosp, cosy_cosp)





# ================================================================
# 障碍检测框 (单一来源)
# ================================================================
def load_obstacle_boxes(cfg: Dict = None) -> Dict:
    """从 YAML 读障碍检测框几何定义 (不依赖 ROS)。

    returns: {
        "front": {"x_min", "x_max", "y_min", "y_max",
                  "z_min", "z_max", "min_points"},
        "left":  {...},
        "right": {...},
    }

    - front: AvoidController.x 段
    - left:  AvoidController.yaw 段
    - right: left 的 y 取反
    """
    if cfg is None:
        from multi_robot_navigation.core.config_loader import load_yaml_config
        cfg = load_yaml_config()

    avd = cfg.get("AvoidController", {})
    x_cfg = avd.get("x", {})
    yaw_cfg = avd.get("yaw", {})

    front = {
        "min_points": int(x_cfg.get("min_points", 10)),
        "x_min": float(x_cfg.get("x_min", 0.1)),
        "x_max": float(x_cfg.get("x_max", 1.2)),
        "y_min": float(x_cfg.get("y_min", -0.25)),
        "y_max": float(x_cfg.get("y_max", 0.25)),
        "z_min": float(x_cfg.get("z_min", -0.2)),
        "z_max": float(x_cfg.get("z_max", 0.5)),
    }

    side_x_min = float(yaw_cfg.get("x_min", -0.4))
    side_x_max = float(yaw_cfg.get("x_max", 0.2))
    side_y_min = float(yaw_cfg.get("y_min", 0.25))
    side_y_max = float(yaw_cfg.get("y_max", 0.4))
    side_z_min = float(yaw_cfg.get("z_min", -0.2))
    side_z_max = float(yaw_cfg.get("z_max", 0.5))
    side_min_points = int(yaw_cfg.get("min_points", 10))

    left = {
        "min_points": side_min_points,
        "x_min": side_x_min,
        "x_max": side_x_max,
        "y_min": side_y_min,
        "y_max": side_y_max,
        "z_min": side_z_min,
        "z_max": side_z_max,
    }
    right = {
        "min_points": side_min_points,
        "x_min": side_x_min,
        "x_max": side_x_max,
        "y_min": -side_y_max,
        "y_max": -side_y_min,
        "z_min": side_z_min,
        "z_max": side_z_max,
    }

    return {
        "front": front,
        "left": left,
        "right": right,
    }