#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""sqrt 制动律与横向控制器 (Yaw / Y)。"""

import math


class SlewRateLimiter:
    def __init__(self, slew: float):
        if slew <= 0.0:
            raise ValueError("slew must be positive")
        self.slew = slew
        self.state = 0.0

    def reset(self, value: float = 0.0):
        self.state = value

    def update(self, target: float, dt: float) -> float:
        if dt <= 0.0:
            return self.state
        step = self.slew * dt
        self.state += min(max(target - self.state, -step), step)
        return self.state


class TimeWindowFilter:
    def __init__(self, arrive_n: int):
        self.arrive_n = max(1, int(arrive_n))
        self._count = 0

    def reset(self):
        self._count = 0

    def update(self, sample: bool) -> bool:
        self._count = self._count + 1 if sample else 0
        return self._count >= self.arrive_n


class YawBrakeController:
    """err_yaw -> (wz, vx_comp, aligned). sqrt 制动律。"""

    def __init__(self,
                 ayaw: float,
                 wz_max: float,
                 yaw_deadband: float,
                 arrive_n: int,
                 dt: float,
                 wz_dead: float = 0.2,
                 vx_comp: float = 0.1):
        self.a_brake = ayaw
        self.v_max = wz_max
        self.deadband = math.radians(yaw_deadband)
        self.dt = dt
        self.wz_dead = wz_dead
        self.vx_comp = vx_comp
        self._slew = SlewRateLimiter(ayaw)
        self._win = TimeWindowFilter(arrive_n)

    def reset(self):
        self._slew.reset()
        self._win.reset()

    def _target(self, err: float) -> float:
        d = max(abs(err) - self.deadband, 0.0)
        if d <= 0.0:
            return 0.0
        v = min(math.sqrt(2.0 * self.a_brake * d), self.v_max)
        return math.copysign(v, err)

    def step(self, err_yaw: float) -> tuple:
        wz = self._slew.update(self._target(err_yaw), self.dt)
        aligned = self._win.update(abs(err_yaw) < self.deadband)
        vx_comp = self.vx_comp if 0.0 < abs(wz) < self.wz_dead else 0.0
        return wz, vx_comp, aligned


class YBrakeController:

    def __init__(self,
                 a_stop: float = 0.5,     # 可执行减速度 [m/s^2] (真机标定!)
                 vy_max: float = 0.25,
                 vy_min: float = 0.2,     # 执行器最小有效速度
                 y_deadband: float = 0.06,
                 slew: float = 0.5,
                 arrive_n: int = 5,
                 dt: float = 0.05):
        self.a_stop = a_stop
        self.v_max = vy_max
        self.v_min = vy_min
        self.deadband = y_deadband
        self.dt = dt
        self._slew = SlewRateLimiter(slew)
        self._win = TimeWindowFilter(arrive_n)
        self._initial_sign = 0.0   # 首次采样符号 (0 = 未记录)
        self._latched = False

    def reset(self):
        self._slew.reset()
        self._win.reset()
        self._initial_sign = 0.0
        self._latched = False

    def step(self, err_y: float) -> tuple:
        # ---- 过零锁存 (第一帧只记方向, 不判穿越) ----
        first = (self._initial_sign == 0.0)
        if first:
            self._initial_sign = (math.copysign(1.0, err_y)
                                  if err_y != 0.0 else 1.0)
        if not self._latched and not first:
            if (err_y == 0.0
                    or math.copysign(1.0, err_y) != self._initial_sign):
                self._latched = True

        # ---- √ 速度曲线 + 死区量化 ----
        if self._latched or abs(err_y) <= self.deadband:
            vy_raw = 0.0
        else:
            d = abs(err_y) - self.deadband
            v = min(math.sqrt(2.0 * self.a_stop * d), self.v_max)
            v = max(v, self.v_min)            # 量化到死区之上, 防卡死
            vy_raw = math.copysign(v, -err_y)
        vy = self._slew.update(vy_raw, self.dt)   # 锁存后 slew 平滑归零, 无指令跳变

        arrived = (self._latched
                   or self._win.update(abs(err_y) < self.deadband))
        return vy, arrived