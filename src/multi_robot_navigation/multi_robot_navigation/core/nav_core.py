#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Pure navigation calculations and constants."""

import math
from typing import NamedTuple


# ================================================================
# 模式
# ================================================================
class Mode:
    IDLE = "IDLE"
    ROTATE = "ROTATE"
    LOS = "LOS"
    AVOID = "AVOID"
    ALIGN = "ALIGN"


def mode_name(mode) -> str:
    return getattr(mode, "name", str(mode))


# ================================================================
# 数据结构
# ================================================================
class Errors(NamedTuple):
    x: float       # 车到终点沿路径方向的剩余距离 (水平面投影)
    y: float       # 横向误差 (左偏为正)
    z: float       # 高度误差 (target_z - cur_z, 高于终点为正)
    yaw: float     # 车头相对路径方向的偏差

    @property
    def yaw_deg(self) -> float:
        return math.degrees(self.yaw)


# ================================================================
# 数学工具
# ================================================================
def norm_angle(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


# ================================================================
# 导航计算 (3D: 平面 x/y/yaw 与原 2D 公式一致, 另增 err_z)
# ================================================================
def compute_errors(cur_x: float, cur_y: float, cur_z: float,
                   cur_yaw: float,
                   target_x: float, target_y: float, target_z: float,
                   path_yaw: float) -> Errors:
    """3D 误差分解。

    err_x = 车到终点沿路径方向的剩余距离 (水平面投影)
    err_y = 横向误差, 左偏为正
    err_z = 高度误差 target_z - cur_z (机器狗上下楼梯)
    err_yaw = 车头相对路径方向的偏差

    平面三通道公式与原 2D 实现逐位一致 (dz=0 时完全退化);
    仅新增 err_z, 不参与平面控制律。
    """
    dx_rem = target_x - cur_x
    dy_rem = target_y - cur_y
    dz_rem = target_z - cur_z
    cp = math.cos(path_yaw)
    sp = math.sin(path_yaw)

    err_x = dx_rem * cp + dy_rem * sp
    err_y = dx_rem * sp - dy_rem * cp
    err_yaw = norm_angle(path_yaw - cur_yaw)

    return Errors(err_x, err_y, dz_rem, err_yaw)