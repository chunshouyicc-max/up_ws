#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""LOS 控制器 v4 — 误差门控速度 + 切入角 shaping。"""

import math

from multi_robot_navigation.core.brake_core import (
    SlewRateLimiter,
    TimeWindowFilter,
)


def _norm(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


def _clamp(v: float, lim: float) -> float:
    return max(-lim, min(lim, v))


class LosController:

    def __init__(self,
                 k_steer: float = 1.0,
                 l_min: float = 0.8,
                 l_max: float = 1.8,
                 beta_cap_deg: float = 12.0,
                 e_deadband: float = 0.08,
                 k_yaw: float = 1.5,
                 wz_max: float = 0.7,
                 slow_yaw_deg: float = 40.0,
                 slow_lat: float = 0.15,
                 vx_min: float = 0.5,
                 vx_max: float = 1.2,
                 ax: float = 0.5,
                 ayaw: float = 0.5,
                 x_deadband: float = 0.05,
                 y_deadband: float = 0.08,
                 yaw_deadband: float = 3.0,
                 arrive_n: int = 5,
                 dt: float = 0.05):
        self.k_steer = k_steer
        self.l_min = l_min
        self.l_max = l_max
        self.beta_cap = math.radians(beta_cap_deg)
        self.e_deadband = e_deadband
        self.k_yaw = k_yaw
        self.wz_max = wz_max
        self.slow_yaw = math.radians(slow_yaw_deg)
        self.slow_lat = slow_lat
        self.vx_min = vx_min
        self.vx_max = vx_max
        self.ax = ax
        self.x_deadband = x_deadband
        self.y_deadband = y_deadband
        self.yaw_deadband_deg = yaw_deadband
        self.yaw_deadband = math.radians(yaw_deadband)
        self.dt = dt

        self._slew_vx = SlewRateLimiter(ax)
        self._slew_wz = SlewRateLimiter(ayaw)
        self._win = TimeWindowFilter(arrive_n)

        self.last_gamma = 0.0

    def reset(self):
        self._slew_vx.reset()
        self._slew_wz.reset()
        self._win.reset()
        self.last_gamma = 0.0

    def step(self, err_x, err_y, current_yaw, path_yaw) -> tuple:
        """返回 (vx, wz, aligned, arrived)。

        vx 单向: s_rem > 0 前进, s_rem <= 0 停 (不能后退);
                s_rem 到 0 时 vx 刚好为 0 (制动律自然收敛)。
        """
        s_rem, e = err_x, err_y

        # ---- 切入角 ----
        if abs(e) <= self.e_deadband:
            gamma = 0.0
        else:
            l_d = min(max(abs(s_rem), self.l_min), self.l_max)
            e_eff = math.copysign(abs(e) - self.e_deadband, e)
            gamma = _clamp(
                math.atan2(-self.k_steer * e_eff, l_d), self.beta_cap)
        self.last_gamma = gamma

        # ---- 航向内环 ----
        heading_err = _norm(path_yaw + gamma - current_yaw)
        wz = self._slew_wz.update(
            _clamp(self.k_yaw * heading_err, self.wz_max), self.dt)

        # ---- vx: 误差门控速度阶梯 (单向制动律) ----
        if abs(heading_err) > self.slow_yaw:
            vx_raw = 0.0
        else:
            v_limit = (self.vx_min if abs(e) > self.slow_lat
                       else self.vx_max)
            if s_rem <= 0.0:
                vx_raw = 0.0
            else:
                v_brake = math.sqrt(2.0 * self.ax * s_rem)
                vx_raw = min(v_brake, v_limit)
        vx = self._slew_vx.update(vx_raw, self.dt)

        # ---- 到达双判据 ----
        arrived = self._win.update(
            s_rem < self.x_deadband and abs(e) < self.y_deadband)

        aligned = abs(_norm(path_yaw - current_yaw)) < self.yaw_deadband
        return vx, wz, aligned, arrived