#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""AvoidController — 避障状态机 (纯计算)。

阶段:
    AVOID       横移避障 (vy 横移)
    RECOVER     前方清空但侧方还有障: 前进 (vx 由外部给, vy=0)
    FORWARD_2S  三方全清: 直行过渡 (计时)

返回约定:
    step(...) -> (vx, vy, done)
        vx = None 表示"用外部 vx" (由 NavController 调 LosController 算)
        done=True 表示避障完成, 交回 LOS

AVOID 阶段 vx 规划:
    vx = sqrt(2*ax*(front_x - avoid_safe_dist))
    front_x = avoid_safe_dist 时 vx = 0 (自然减速, 非硬刹)
"""

import math


class AvoidController:

    def __init__(self,
                 vy_avoid: float = 0.3,
                 avoid_forward_time: float = 2.0,
                 avoid_safe_dist: float = 0.6,
                 ax: float = 0.5,
                 dt: float = 0.05):
        self.vy_avoid = vy_avoid
        self.avoid_forward_time = avoid_forward_time
        self.avoid_safe_dist = avoid_safe_dist
        self.ax = ax
        self.dt = dt

        self._phase = "AVOID"
        self._dir = 0.0
        self._forward_start = None

    @property
    def phase(self) -> str:
        return self._phase

    def reset(self):
        self._phase = "AVOID"
        self._dir = 0.0
        self._forward_start = None

    # ------------------------------------------------------------------
    def _compute_avoid_vy(self, l_front, r_front, left, right, err_y):
        if (l_front or r_front) and left and right:
            return 0.0

        if l_front and not r_front:
            preferred = -1.0
        elif r_front and not l_front:
            preferred = +1.0
        elif l_front and r_front:
            preferred = +1.0 if err_y > 0.0 else -1.0
        else:
            preferred = +1.0 if err_y > 0.0 else -1.0

        if preferred > 0.0:
            if left:
                if right:
                    return 0.0
                return -abs(self.vy_avoid)
            return abs(self.vy_avoid)
        else:
            if right:
                if left:
                    return 0.0
                return abs(self.vy_avoid)
            return -abs(self.vy_avoid)

    # ------------------------------------------------------------------
    def step(self,
             front_obs: bool,
             left_obs: bool,
             right_obs: bool,
             front_x,
             l_front: bool,
             r_front: bool,
             err_y: float,
             time_now: float) -> tuple:
        """返回 (vx, vy, done)。

        vx = None 表示"用外部 vx" (由 NavController 调 LosController 算)。
        """

        # ---------------- AVOID ----------------
        if self._phase == "AVOID":
            # 三方向都堵 -> 停
            if front_obs and left_obs and right_obs:
                return 0.0, 0.0, False

            # 前方清空 -> RECOVER
            if not front_obs:
                self._phase = "RECOVER"
                self._dir = 0.0
                return 0.0, 0.0, False

            # 锁定方向
            if abs(self._dir) < 1e-6:
                self._dir = self._compute_avoid_vy(
                    l_front, r_front, left_obs, right_obs, err_y)
            else:
                if self._dir > 0.0 and left_obs:
                    new_dir = self._compute_avoid_vy(
                        l_front, r_front, left_obs, right_obs, err_y)
                    if new_dir != self._dir:
                        self._dir = new_dir
                elif self._dir < 0.0 and right_obs:
                    new_dir = self._compute_avoid_vy(
                        l_front, r_front, left_obs, right_obs, err_y)
                    if new_dir != self._dir:
                        self._dir = new_dir

            vy = self._dir

            # vx: 制动律, front_x = avoid_safe_dist 时 vx = 0
            d_rem = max(front_x - self.avoid_safe_dist, 0.0)
            vx = math.sqrt(2.0 * self.ax * d_rem)
            return vx, vy, False

        # ---------------- RECOVER ----------------
        if self._phase == "RECOVER":
            # 前方又堵 -> 回 AVOID
            if front_obs:
                self._phase = "AVOID"
                self._dir = 0.0
                return 0.0, 0.0, False

            # 三方全清 -> 进 FORWARD_2S (计时从 0 开始)
            if not left_obs and not right_obs:
                self._phase = "FORWARD_2S"
                self._forward_start = time_now
                return None, 0.0, False

            # 还有侧障: 前进 (外部 vx), vy = 0
            return None, 0.0, False

        # ---------------- FORWARD_2S ----------------
        if self._phase == "FORWARD_2S":
            # 任一方有障 -> 回 AVOID (计时清零)
            if front_obs or left_obs or right_obs:
                self._phase = "AVOID"
                self._forward_start = None
                self._dir = 0.0
                return 0.0, 0.0, False

            # 三方全清持续 avoid_forward_time -> 完成
            if (self._forward_start is not None
                    and time_now - self._forward_start
                    >= self.avoid_forward_time):
                self.reset()
                return 0.0, 0.0, True

            # 三方全清但没到时间 -> 继续等 (外部 vx)
            return None, 0.0, False

        # 未知 phase -> 停
        return 0.0, 0.0, False