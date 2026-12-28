#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
NavController — 统一导航控制器

BR omni 模式用连续多点段同步控制平移与朝向。
传统模式订阅 /nav_path:
    - 0 点且带发送时间戳 -> 停止当前段并确认
    - 1 点  -> ROTATE (原地旋转)
    - 2 点  -> 首端 ROTATE (原地对准航线角 path_yaw) -> LOS
               (直线巡航, 可切 AVOID / ALIGN)
"""

from collections import deque
import json
import os
import math
from multi_robot_navigation.core.omni import OmniLOS
from multi_robot_navigation.core.motion import BodyVelocity, ScanHistory, reproject
from multi_robot_navigation.core.motion_log import MotionLog
import time
import numpy as np
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py.point_cloud2 import read_points_numpy
from multi_robot_navigation.core.sweep import project, blocked, ObstacleWait, inside_body, body_detail, limit_exit

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, TwistStamped
from nav_msgs.msg import Path
from std_msgs.msg import Bool, String
from tf2_ros import Buffer, TransformListener, TransformException

from multi_robot_navigation.core.brake_core import (
    YawBrakeController,
    YBrakeController,
)
from multi_robot_navigation.core.los_core import LosController
from multi_robot_navigation.core.avoid_core import AvoidController
from multi_robot_navigation.core.config_loader import load_yaml_config
from multi_robot_navigation.core.nav_core import (
    Mode,
    compute_errors,
    norm_angle,
)
from multi_robot_navigation.utils.nav_protocol import segment_id
from multi_robot_navigation.utils.geometry_utils import quaternion_to_yaw


class NavController(Node):

    def __init__(self):
        super().__init__("nav_controller")

        self.global_frame = self.declare_parameter('global_frame', 'map').value
        self.omni = self.declare_parameter('omni', False).value
        self.tf_timeout = self.declare_parameter('tf_timeout', 0.0).value
        cfg = load_yaml_config()
        nav_cfg = cfg.get("NavController", {})
        yaw_cfg = cfg.get("YawBrakeController", {})
        y_cfg = cfg.get("YBrakeController", {})
        los_cfg = cfg.get("LosController", {})
        avd_cfg = cfg.get("AvoidController", {})

        self.omni_cfg = dict(los_cfg)
        if self.omni:
            load = self.declare_parameter('payload', 'empty').value
            factor = cfg['PayloadScale'][load]
            if not 0 < factor <= 1:
                raise ValueError('Invalid payload scale')
            for key in ('ax','ayaw','vx_max','wz_max','jerk','yaw_jerk'):
                self.omni_cfg[key] *= factor
            self.get_logger().info(f'全向控制载荷 {load} 速度、加速度及 jerk 倍率 {factor}')
        self.operations = json.loads(os.environ.get('BR_OPERATIONS', '[]')) if self.omni else []
        self.track = None
        self.dt = float(nav_cfg.get("control_period", 0.05))
        self.arrive_n = int(nav_cfg.get("arrive_n", 5))
        self.tf_offset_x = float(avd_cfg.get("tf_offset_x", 0.4))
        self.yaw_deadband_deg = float(yaw_cfg.get("yaw_deadband", 0.5))

        self.yaw_ctrl = YawBrakeController(
            ayaw=float(yaw_cfg.get("ayaw", 0.5)),
            wz_max=float(yaw_cfg.get("wz_max", 0.7)),
            yaw_deadband=float(yaw_cfg.get("yaw_deadband", 0.5)),
            arrive_n=self.arrive_n,
            dt=self.dt,
            wz_dead=float(yaw_cfg.get("wz_dead", 0.2)),
            vx_comp=float(yaw_cfg.get("vx_comp", 0.15)),
        )

        self.los = LosController(
            k_steer=float(los_cfg.get("k_steer", 1.0)),
            l_min=float(los_cfg.get("l_min", 0.8)),
            l_max=float(los_cfg.get("l_max", 1.8)),
            beta_cap_deg=float(los_cfg.get("beta_cap_deg", 12.0)),
            e_deadband=float(los_cfg.get("e_deadband", 0.08)),
            k_yaw=float(los_cfg.get("k_yaw", 1.5)),
            wz_max=float(los_cfg.get("wz_max", 0.7)),
            slow_yaw_deg=float(los_cfg.get("slow_yaw_deg", 40.0)),
            slow_lat=float(los_cfg.get("slow_lat", 0.15)),
            vx_min=float(los_cfg.get("vx_min", 0.5)),
            vx_max=float(los_cfg.get("vx_max", 1.2)),
            ax=float(los_cfg.get("ax", 0.5)),
            ayaw=float(los_cfg.get("ayaw", 0.5)),
            x_deadband=float(los_cfg.get("x_deadband", 0.05)),
            y_deadband=float(los_cfg.get("y_deadband", 0.08)),
            yaw_deadband=float(los_cfg.get("yaw_deadband", 3.0)),
            arrive_n=self.arrive_n,
            dt=self.dt,
        )

        self.y_ctrl = YBrakeController(
            a_stop=float(y_cfg.get("a_stop", 0.5)),
            vy_max=float(y_cfg.get("vy_max", 0.25)),
            vy_min=float(y_cfg.get("vy_min", 0.2)),
            y_deadband=float(y_cfg.get("y_deadband", 0.06)),
            slew=float(y_cfg.get("slew", 0.5)),
            arrive_n=self.arrive_n,
            dt=self.dt,
        )

        self.z_deadband = float(los_cfg.get("z_deadband", 0.15))

        self.brake_dist = (self.los.vx_max ** 2) / (2.0 * self.los.ax)
        self.avoid_ctrl = AvoidController(
            vy_avoid=float(avd_cfg.get("vy_avoid", 0.3)),
            avoid_forward_time=float(
                avd_cfg.get("avoid_forward_time", 2.0)),
            avoid_safe_dist=float(avd_cfg.get("avoid_safe_dist", 0.6)),
            ax=float(los_cfg.get("ax", 0.5)),
            dt=self.dt,
        )

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.cmd_pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self._segment_id = ""
        self.stopped_pub = self.create_publisher(String, "/nav_stopped", 10)
        self.complete_pub = self.create_publisher(
            String, "/nav_complete", 10)
        self.create_subscription(Path, "/nav_path", self.path_cb, 10)
        self.create_subscription(
            String, "/obstacle_state", self.obs_cb, 10)
        self.create_subscription(String, "/nav_pause", self.pause_cb, 10)
        self.create_subscription(String, "/nav_resume", self.resume_cb, 10)
        self.create_subscription(String, "/nav_cancel", self.cancel_cb, 10)

        self.mode = Mode.IDLE
        self.is_active = False
        self.is_paused = False

        self.l_front = False
        self.r_front = False
        self.front_obs = False
        self.left_obs = False
        self.right_obs = False
        self.front_x = None

        self.target_yaw = None
        self.target_x = None
        self.target_y = None
        self.target_z = None
        self.path_yaw = None

        self._align_phase = "YAW"
        self._rotate_then_los = False   # 首端 ROTATE 完成后进 LOS

        self._last_vx = 0.0
        self._last_vy = 0.0
        self._last_wz = 0.0

        self._last_tel = float("-inf")

        self.guard = self.declare_parameter("cloud_guard",False).value
        self.dense = self.declare_parameter('dense_cloud', False).value
        self.cloud_topic = '/br/nav_cloud' if self.dense else '/fastlio2/body_cloud'
        self.cloud_time = None
        self.pilot = None
        self.support = ScanHistory(.65,cell=.08,limit=11000)
        self.floor_xy = np.empty((0,2))
        self.predicted = np.empty((0,2))
        area = json.loads(os.environ.get('BR_ARENA','null'))
        if area:
            from multi_robot_navigation.core.arena import Arena
            from multi_robot_navigation.core.local_grid import MovingReturns
            from multi_robot_navigation.core.bypass import LocalPilot
            from multi_robot_navigation.utils.local_debug import LocalDebug
            if not self.omni or self.global_frame != 'field' or not self.dense or not self.guard:
                raise ValueError('Field bypass requires guarded BR perception')
            self.pilot = LocalPilot(Arena(area))
            self.dynamic = MovingReturns()
            self.debug = LocalDebug(self)
            self.blocked_pub = self.create_publisher(String,'/br/route_blocked',1)
        self.guard_xy = np.empty((0,2))
        self.scan_origin = self.compensated = None
        self.history_xy = np.empty((0,2))
        self._pending_scans = deque(maxlen=4)
        self.memory = ScanHistory(cfg['Motion']['memory_s'])
        self.velocity = BodyVelocity()
        self.measured = self.odom_stamp = self.wheels = None
        folder = os.environ.get('BR_MOTION_LOG')
        self.motion_log = MotionLog(folder, self.get_logger()) if self.omni and folder else None
        if self.motion_log:
            self.get_logger().info(f"运动日志 {self.motion_log.path}")
            self.create_subscription(TwistStamped, '/br/preview/wheel_twist', self.wheel_cb, 1)
        self._tf_error = ""
        self._last_pose = None
        self._last_pose_stamp = None
        self._cloud_error = "尚未收到点云"
        if self.guard:
            values = self.declare_parameter("base_from_imu",np.eye(4).flatten().tolist()).value
            self.base_from_imu = np.array(values).reshape(4,4)
            self.create_subscription(PointCloud2, self.cloud_topic, self.cloud_cb, 1)
        self._progress = None
        self._wait = ObstacleWait()
        self._fault = False
        self._awaiting_route = False
        self.create_timer(self.dt, self.control_loop)
        if self.global_frame == 'field':
            self.ready_pub = self.create_publisher(Bool,'/br/controller_ready',1)
            self.create_timer(.1,self.report_ready)

        self.get_logger().info("🚀 NavController 已启动")

    def path_cb(self, msg: Path):
        if msg.poses and msg.header.frame_id != self.global_frame:
            self.get_logger().error("Rejected path in unexpected frame")
            return
        token = segment_id(msg)
        if not msg.poses and token:
            # Acknowledge even if the old segment finished just before stop.
            self._stop_segment()
            self.stopped_pub.publish(String(data=token))
            return
        if self.is_active:
            self.get_logger().warn("⚠️ 导航中, 忽略新路径")
            return

        self._wait = ObstacleWait()
        self._fault = False
        self._awaiting_route = False
        self._last_pose = None
        self._last_pose_stamp = None
        self._progress = None
        n = len(msg.poses)

        if self.omni:
            if n < 2:
                self.get_logger().error("OMNI 需要至少两点，同点可转向")
                return
            start = msg.poses[0].pose.position
            origin = (start.x, start.y)
            targets = []
            for entry in msg.poses[1:]:
                p, q = entry.pose.position, entry.pose.orientation
                target = (p.x, p.y, p.z, quaternion_to_yaw(q))
                if (not all(map(math.isfinite, origin + target))
                        or not math.isclose(math.hypot(q.x, q.y, q.z, q.w), 1., abs_tol=.001)):
                    self.get_logger().error("OMNI 无效路径")
                    return
                targets.append(target)
            self.track = OmniLOS(origin, targets[-1], self.operations, self.omni_cfg,
                                 self.dt, self.arrive_n, via=targets[:-1])
            if self.pilot:
                self.pilot.reset()
            self.mode = "OMNI"
            self._segment_id = token
            self.is_active = True
            self.is_paused = False
            self._last_tel = float("-inf")
            return

        if n == 1:
            self._segment_id = token
            self.target_yaw = quaternion_to_yaw(
                msg.poses[0].pose.orientation)
            self.mode = Mode.ROTATE
            self._rotate_then_los = False
            self.yaw_ctrl.reset()
            self.is_active = True
            self.is_paused = False
            self._last_tel = float("-inf")
            self.get_logger().info(
                f"📥 ROTATE 目标 yaw="
                f"{math.degrees(self.target_yaw):+.1f}°"
            )

        elif n == 2:
            p0 = msg.poses[0].pose.position
            p1 = msg.poses[1].pose.position
            dx = p1.x - p0.x
            dy = p1.y - p0.y
            if abs(dx) < 1e-6 and abs(dy) < 1e-6:
                self.get_logger().error(
                    "❌ 两点重合 (原地旋转请发 1 个 pose)")
                return

            self._segment_id = token
            self.target_x = p1.x
            self.target_y = p1.y
            self.target_z = p1.z
            self.path_yaw = math.atan2(dy, dx)

            # 首端 ROTATE: 原地对准航线角, 完成后进 LOS
            self.target_yaw = self.path_yaw
            self.mode = Mode.ROTATE
            self._rotate_then_los = True
            self.yaw_ctrl.reset()
            self.is_active = True
            self.is_paused = False
            self._last_tel = float("-inf")
            self.get_logger().info(
                f"📥 LOS 段 ({p0.x:+.2f},{p0.y:+.2f})->"
                f"({p1.x:+.2f},{p1.y:+.2f}) | "
                f"首端 ROTATE 对准 path_yaw="
                f"{math.degrees(self.path_yaw):+.1f}°"
            )

        else:
            self.get_logger().error(
                f"❌ /nav_path 需 1 或 2 点, 收到 {n}")

    def obs_cb(self, msg: String):
        raw = (msg.data or "").strip()
        parts = [p.strip() for p in raw.split(",") if p.strip()]

        self.l_front = False
        self.r_front = False
        self.left_obs = False
        self.right_obs = False
        self.front_x = None

        for p in parts:
            if ":" in p:
                name, val = p.split(":", 1)
                name = name.strip()
                try:
                    v = float(val)
                except ValueError:
                    v = None
            else:
                name = p
                v = None

            if name == "l_front":
                self.l_front = True
                self.front_x = v
            elif name == "r_front":
                self.r_front = True
                self.front_x = v
            elif name == "left":
                self.left_obs = True
            elif name == "right":
                self.right_obs = True

        self.front_obs = self.l_front or self.r_front

    def _reset_obstacle_cache(self):
        self.l_front = False
        self.r_front = False
        self.front_obs = False
        self.left_obs = False
        self.right_obs = False
        self.front_x = None

    def pause_cb(self, msg: String):
        if not self.is_active:
            self.get_logger().warn("⚠️ 无任务, 忽略 pause")
            return
        if self.is_paused:
            return
        self.is_paused = True
        self._publish_stop("PAUSE")
        self.get_logger().info("⏸️ 导航暂停")

    def resume_cb(self, msg: String):
        if not self.is_active:
            self.get_logger().warn("⚠️ 无任务, 忽略 resume")
            return
        if not self.is_paused or self._fault:
            return
        self._progress = None
        self.is_paused = False
        self.los.reset()
        self.avoid_ctrl.reset()
        self.yaw_ctrl.reset()
        self.y_ctrl.reset()
        self._last_tel = float("-inf")
        self.get_logger().info("▶️ 导航恢复")

    def cancel_cb(self, msg: String):
        if not self.is_active:
            self.get_logger().warn("⚠️ 无任务, 忽略 cancel")
            return
        self._stop_segment()
        self.get_logger().info("🛑 导航取消 -> IDLE")

    def _stop_segment(self):
        self._publish_stop("CANCEL")
        if self.pilot:
            self.pilot.reset()
        self._segment_id = ""
        self.is_active = False
        self.is_paused = False
        self.mode = Mode.IDLE
        self._rotate_then_los = False
        self._reset_obstacle_cache()
        self.los.reset()
        self.avoid_ctrl.reset()
        self.yaw_ctrl.reset()
        self.y_ctrl.reset()

    @staticmethod
    def _position_text(pose):
        x, y, z, yaw = pose
        return f"({x:+.3f},{y:+.3f},{z:+.3f}) m yaw={math.degrees(yaw):+.2f}°"

    def _tf_links(self):
        details = []
        for parent,child in [('field','map'),('map','odom'),('odom','body'),('body','base_link')]:
            try:
                t = self.tf_buffer.lookup_transform(parent,child,rclpy.time.Time())
                if child in ('odom','body'):
                    age = (self.get_clock().now()-rclpy.time.Time.from_msg(t.header.stamp)).nanoseconds
                    details.append(f"{parent}→{child}={age/1e6:.1f} ms")
            except Exception as exc:
                details.append(f"{parent}→{child} 查询失败({type(exc).__name__})")
        return " ".join(details)

    def _get_pose(self):
        self._tf_error = ""
        try:
            t = self.tf_buffer.lookup_transform(
                self.global_frame, "base_link", rclpy.time.Time())
            age = (self.get_clock().now() - rclpy.time.Time.from_msg(t.header.stamp)).nanoseconds * 1e-9
            if self.tf_timeout > 0 and not -0.05 <= age <= self.tf_timeout:
                self._tf_error = (f"TF {'超时' if age>0 else '时间戳超前'} age={age*1000:.1f} ms "
                                  f"允许=[-50,{self.tf_timeout*1000:.0f}] ms")
                return None
        except Exception as exc:
            self._tf_error = f"TF 查询失败 {type(exc).__name__} {exc}"
            return None
        self.pose_stamp = rclpy.time.Time.from_msg(t.header.stamp).nanoseconds
        p = t.transform.translation
        yaw = quaternion_to_yaw(t.transform.rotation)
        return p.x, p.y, p.z, yaw

    def control_loop(self):
        if not self.is_active:
            return

        if self._awaiting_route:
            self._publish_stop("REPLAN")
            return

        if self.is_paused:
            self._publish_stop("LOCK" if self._fault else "PAUSE")
            return

        pose = self._get_pose()
        if pose is None or not all(map(math.isfinite, pose)):
            detail = self._tf_error or f"无效位姿 {pose}"
            self._hold(f"定位异常 {self.global_frame}→base_link {detail}", self._tf_links)
            return
        if self.global_frame == 'field':
            x,y,z,yaw = pose
            now = time.monotonic()
            if self._progress:
                px,py,pz,pa,last = self._progress
                moved = math.hypot(x-px,y-py)
                angle = abs(norm_angle(yaw-pa))
                if moved > .35 or abs(z-pz) > .18 or angle > math.radians(20):
                    triggers = []
                    if moved > .35:
                        triggers.append(f"ΔXY={moved:.4f} m > 0.35 m")
                    if abs(z-pz) > .18:
                        triggers.append(f"|ΔZ|={abs(z-pz):.4f} m > 0.18 m")
                    if angle > math.radians(20):
                        triggers.append(f"|Δyaw|={math.degrees(angle):.3f}° > 20°")
                    self._hold(f"位姿突变 {'，'.join(triggers)} "
                               f"参考={self._position_text((px,py,pz,pa))} "
                               f"当前={self._position_text(pose)} 间隔={(now-last)*1000:.1f} ms")
                    return
                if moved < .025 and angle < math.radians(2):
                    if now-last > 10:
                        self._hold("超过 10 s 无运动进展")
                        return
                else:
                    self._progress = None
            if self._progress is None:
                self._progress = (x,y,z,yaw,now)

        self._last_pose = pose
        if self.omni:
            self._last_pose_stamp = self.pose_stamp
            self._observe_motion()
            if self.compensated is not None and inside_body(self.compensated):
                self._hold("运动补偿后车身范围有障碍",lambda: body_detail(self.compensated))
                return
            if self.pilot and not self._local_ready(pose):
                return
        if self._wait.command is not None:
            if not self._cloud_fresh():
                self._hold("障碍点云异常", self._cloud_detail)
                return
            points = self._sweep_points()
            unsafe = self.pilot and self.pilot.safe(pose,self._wait.command,points)
            state = self._wait.check(points,self.cloud_time.nanoseconds,
                                     time.monotonic(),current=self.guard_xy,unsafe=unsafe)
            if state == 'lock':
                if inside_body(self.guard_xy):
                    self._hold("等待中车身范围有障碍", self._body_detail)
                else:
                    self._hold(f"通行等待超时 {time.monotonic()-self._wait.started:.2f} s "
                               f"连续清空={self._wait.clear_count}/3", self._cloud_detail)
                return
            if state == 'wait':
                self._publish_stop('WAIT')
                return
            self._progress = None
            self.los.reset()
            self.yaw_ctrl.reset()
            self.y_ctrl.reset()
            self.avoid_ctrl.reset()
            self.get_logger().info("连续三帧通行，重新起步")

        if self.omni:
            if self.guard and not self._cloud_fresh():
                self._hold("障碍点云异常", self._cloud_detail)
                return
            if self.guard and inside_body(self.guard_xy):
                self._hold("车身范围有障碍", self._body_detail)
                return
            previous = self._last_vx, self._last_vy, self._last_wz
            active = self.pilot.active(self.track) if self.pilot else self.track
            cmd, done = active.step(pose, previous, self.pose_stamp,
                                        measured=self.measured,
                                        obstacles=self._sweep_points() if self.guard else None)
            if done and active is not self.track:
                self._publish_stop('REJOIN')
                self.pilot.rejoin(self.track)
                self.get_logger().info('绕行结束，恢复原目标和夹爪对准')
            elif done:
                self._finish(self.track.status)
            else:
                self._publish(*cmd)
                if time.monotonic() - self._last_tel >= .5:
                    self._last_tel = time.monotonic()
                    self.get_logger().info(('DETOUR ' if active is not self.track else '')+active.status)
            return

        cur_x, cur_y, cur_z, cur_yaw = pose

        old_mode = self.mode

        if self.mode == Mode.ROTATE:
            self._run_rotate(cur_yaw)
        elif self.mode == Mode.LOS:
            self._run_los(cur_x, cur_y, cur_z, cur_yaw)
        elif self.mode == Mode.AVOID:
            self._run_avoid(cur_x, cur_y, cur_z, cur_yaw)
        elif self.mode == Mode.ALIGN:
            self._run_align(cur_x, cur_y, cur_z, cur_yaw)

        if old_mode != self.mode:
            self.get_logger().info(f"🔄 {old_mode} -> {self.mode}")

        self._log_telemetry(cur_x, cur_y, cur_z, cur_yaw)

    def _run_rotate(self, cur_yaw):
        err_yaw = norm_angle(self.target_yaw - cur_yaw)
        wz, vx_comp, aligned = self.yaw_ctrl.step(err_yaw)
        self._publish(vx_comp, 0.0, wz)
        if self._wait.command is not None or self._fault:
            return

        if aligned:
            if self._rotate_then_los:
                # 首端对准完成 -> 重置 LOS 初始状态再切入
                self._rotate_then_los = False
                self.mode = Mode.LOS
                self.los.reset()
                self.avoid_ctrl.reset()
                self._reset_obstacle_cache()
                self.get_logger().info(
                    "🎯 首端 ROTATE 完成 -> LOS | "
                    f"err_yaw={math.degrees(abs(err_yaw)):.2f}°")
            else:
                self._finish(
                    f"ROTATE err_yaw={math.degrees(abs(err_yaw)):.2f}°")

    def _run_los(self, cur_x, cur_y, cur_z, cur_yaw):
        err = compute_errors(
            cur_x, cur_y, cur_z, cur_yaw,
            self.target_x, self.target_y, self.target_z, self.path_yaw)

        if self._should_avoid(err.x, self.front_obs, self.front_x):
            self.mode = Mode.AVOID
            self.avoid_ctrl.reset()
            return

        vx, wz, aligned, arrived = self.los.step(
            err.x, err.y, cur_yaw, self.path_yaw)

        if err.x < self.los.x_deadband:
            y_ok = abs(err.y) < self.los.y_deadband
            yaw_ok = abs(err.yaw) < self.los.yaw_deadband
            z_ok = abs(err.z) < self.z_deadband

            if y_ok and yaw_ok and z_ok:
                if arrived:
                    self._finish(
                        f"LOS err_x={err.x:+.3f}m err_y={err.y:+.3f}m "
                        f"err_z={err.z:+.3f}m")
                    return
                self._publish(0.0, 0.0, 0.0)
                return

            self._publish(0.0, 0.0, 0.0)
            self._enter_align(err.yaw, err.y, err.x)
            return

        self._publish(vx, 0.0, wz)

    def _enter_align(self, err_yaw, err_y, err_x):
        self.mode = Mode.ALIGN
        self.yaw_ctrl.reset()
        self.y_ctrl.reset()
        if abs(err_yaw) < self.los.yaw_deadband:
            self._align_phase = "LAT"
        else:
            self._align_phase = "YAW"
        self.get_logger().info(
            f"🎯 进入 ALIGN (err_yaw={math.degrees(err_yaw):+.2f}° "
            f"err_x={err_x:+.3f}m, err_y={err_y:+.3f}m)")

    def _run_align(self, cur_x, cur_y, cur_z, cur_yaw):
        err = compute_errors(
            cur_x, cur_y, cur_z, cur_yaw,
            self.target_x, self.target_y, self.target_z, self.path_yaw)

        if self._align_phase == "YAW":
            wz, _, _ = self.yaw_ctrl.step(err.yaw)
            self._publish(0.0, 0.0, wz)
            if abs(err.yaw) < self.los.yaw_deadband:
                self._align_phase = "LAT"
                self.get_logger().info("🎯 ALIGN YAW 完成 -> LAT")
            return

        if self._align_phase == "LAT":
            if err.y > 0 and self.right_obs:
                self._publish(0.0, 0.0, 0.0)
                return
            if err.y < 0 and self.left_obs:
                self._publish(0.0, 0.0, 0.0)
                return

            vy, arrived = self.y_ctrl.step(err.y)
            self._publish(0.0, vy, 0.0)
            if self._wait.command is not None or self._fault:
                return
            if arrived:
                # err.y 和 err.yaw 都到位, 检查 err.x 和 err_z
                if (err.x < self.los.x_deadband
                        and abs(err.z) < self.z_deadband):
                    self._finish(
                        f"ALIGN err_x={err.x:+.3f}m "
                        f"err_y={err.y:+.3f}m "
                        f"err_z={err.z:+.3f}m "
                        f"err_yaw={math.degrees(err.yaw):+.2f}°")
                else:
                    # err.x 没到 -> 回 LOS 重修 err.x
                    self.get_logger().info(
                        f"🔄 ALIGN 完成但 err_x={err.x:+.3f}m "
                        f"未到死区, 回 LOS")
                    self.mode = Mode.LOS
                    self.los.reset()
            return

    def _run_avoid(self, cur_x, cur_y, cur_z, cur_yaw):
        err = compute_errors(
            cur_x, cur_y, cur_z, cur_yaw,
            self.target_x, self.target_y, self.target_z, self.path_yaw)

        if err.x < self.los.x_deadband:
            self._publish(0.0, 0.0, 0.0)
            y_ok = abs(err.y) < self.los.y_deadband
            yaw_ok = abs(err.yaw) < self.los.yaw_deadband
            z_ok = abs(err.z) < self.z_deadband
            if y_ok and yaw_ok and z_ok:
                self._finish(
                    f"AVOID->终点 err_x={err.x:+.3f}m "
                    f"err_y={err.y:+.3f}m err_z={err.z:+.3f}m")
            else:
                self._enter_align(err.yaw, err.y, err.x)
            return

        vx_ext, vy, done = self.avoid_ctrl.step(
            self.front_obs, self.left_obs, self.right_obs,
            self.front_x, self.l_front, self.r_front,
            err.y, time.monotonic())

        if vx_ext is None:
            vx, _, _, _ = self.los.step(
                err.x, err.y, cur_yaw, self.path_yaw)
        else:
            vx = vx_ext

        self._publish(vx, vy, 0.0)

        if done:
            self.get_logger().info("✅ 避障完成, 回 LOS")
            self.los.reset()
            self.mode = Mode.LOS

    def _should_avoid(self, err_x_rem, front_obs, front_x) -> bool:
        if not front_obs:
            return False

        if err_x_rem >= self.brake_dist:
            return True

        if front_x is None:
            return True

        lidar_to_goal = err_x_rem - self.tf_offset_x
        if front_x > lidar_to_goal:
            return False

        return True

    def _finish(self, detail: str):
        self._publish_stop("ARRIVED")
        self.complete_pub.publish(String(data=self._segment_id))
        self._segment_id = ""
        self.is_active = False
        self.is_paused = False
        self.mode = Mode.IDLE
        self._rotate_then_los = False
        self._reset_obstacle_cache()
        self.get_logger().info(f"✅ 完成 | {detail}")

    def _cloud_fresh(self):
        return self.cloud_time is not None and -.05 <= (self.get_clock().now()-self.cloud_time).nanoseconds*1e-9 <= .35

    def report_ready(self):
        current = self._get_pose()
        ok = current is not None and all(map(math.isfinite, current))
        if self.guard:
            ok = ok and self._cloud_fresh()
        self.ready_pub.publish(Bool(data=ok))

    def wheel_cb(self, msg):
        v = msg.twist
        if msg.header.frame_id == 'base_link':
            self.wheels = (rclpy.time.Time.from_msg(msg.header.stamp).nanoseconds,
                           v.linear.x, v.linear.y, v.angular.z)

    def _observe_motion(self):
        # The rolling obstacle model and speed estimate must not inherit PGO jumps.
        self.measured = self.odom_stamp = self.compensated = None
        self.history_xy = self.floor_xy = self.predicted = np.empty((0,2))
        now = self.get_clock().now().nanoseconds
        try:
            tf = self.tf_buffer.lookup_transform('odom', 'base_link', rclpy.time.Time())
            ns = rclpy.time.Time.from_msg(tf.header.stamp).nanoseconds
            if not -50000000 <= now-ns <= 250000000:
                return
            pose = self._planar(tf)
            self.odom_stamp = ns
            self.measured = self.velocity.update(ns, pose)
            while self._pending_scans:
                stamp, xy, floor, solids = self._pending_scans[0]
                if stamp.nanoseconds > ns:
                    break  # TF may arrive after the corresponding cloud.
                self._pending_scans.popleft()
                if now-stamp.nanoseconds >= max(self.memory.ttl,self.support.ttl):
                    continue
                try:
                    source = self.tf_buffer.lookup_transform('odom','base_link',stamp)
                    origin = self._planar(source)
                    if stamp == self.cloud_time:
                        self.scan_origin = origin
                    self.memory.add(stamp.nanoseconds, xy, origin)
                    if self.pilot:
                        self.support.add(stamp.nanoseconds, floor, origin)
                        self.dynamic.update(solids, origin, stamp.nanoseconds)
                except (TransformException, ValueError):
                    continue  # Raw current scan still guards the robot.
            if self.scan_origin is not None and self.dense:
                self.compensated = reproject(self.guard_xy, self.scan_origin,pose)
            self.history_xy = self.memory.query(now, pose)
            if self.pilot:
                self.floor_xy = self.support.query(now, pose)
                self.predicted = self.dynamic.query(pose, now)
                if len(self.predicted):
                    self.history_xy = np.concatenate((self.history_xy,self.predicted))
        except (TransformException, ValueError):
            return

    @staticmethod
    def _planar(tf):
        p = tf.transform.translation
        pose = (p.x, p.y, quaternion_to_yaw(tf.transform.rotation))
        if not all(map(math.isfinite, pose)):
            raise ValueError('Invalid odom pose')
        return pose

    def _sweep_points(self):
        current = self.guard_xy if self.compensated is None else self.compensated
        if len(self.history_xy):
            return np.concatenate((current, self.history_xy))
        return current

    def _local_ready(self, pose):
        if not self._cloud_fresh():
            self._hold("障碍点云异常",self._cloud_detail)
            return False
        if inside_body(self.guard_xy):
            self._hold("车身范围有障碍",self._body_detail)
            return False
        pilot = self.pilot
        if (pilot.arena.foot.hit(self.guard_xy)
                or (self.compensated is not None and pilot.arena.foot.hit(self.compensated))):
            self._hold("夹爪或载荷外廓命中障碍",self._cloud_detail)
            return False
        try:
            if not pilot.arena.valid(pose):
                self._hold("当前位置或外廓越过场地边界")
                return False
            if not pilot.arena.valid(self.track.goal):
                self._hold("目标外廓不在允许区域")
                return False
            now = time.monotonic()
            revision = pilot.revisions
            self.debug.forecast(self.predicted, self.odom_stamp)
            state = pilot.refresh(self.track, pose, self._sweep_points(), self.floor_xy,
                                  now,self.debug.publish,self.cloud_time.nanoseconds)
            if pilot.revisions != revision:
                self._wait = ObstacleWait()
                self.get_logger().info(f'启用局部绕行 路点={len(pilot.detour.points)}')
                self._publish_stop('BYPASS_START')
                return False
        except (ValueError, RuntimeError, ArithmeticError) as exc:
            self._hold(f"局部规划异常 {exc}")
            return False
        if state == 'CHECK_CLEAR':
            self._publish_stop('CHECK_CLEAR')
            return False
        if state in ('BLOCKED','STALE_GRID'):
            self._publish_stop(state)
            if pilot.hold_since is None:
                pilot.hold_since = now
            elif now-pilot.hold_since >= 2.:
                if state == 'BLOCKED' and pilot.detour is None:
                    self._awaiting_route = True
                    self.get_logger().warning(f'原路持续受阻，保持零速度并请求备用路线 {self._segment_id}')
                    self.blocked_pub.publish(String(data=json.dumps(
                        dict(token=self._segment_id,leg=self.track.index))))
                else:
                    self._hold(f'局部规划超时 {state}',self._cloud_detail)
            return False
        pilot.hold_since = None
        return True

    def _record(self, state):
        if self.motion_log is None or self.track is None or not self.is_active:
            return
        now = self.get_clock().now().nanoseconds
        t = self.pilot.active(self.track) if self.pilot else self.track
        if t is not self.track and state == 'TRACK':
            state = 'DETOUR'
        wheels = self.wheels if self.wheels and 0 <= now-self.wheels[0] < 150000000 else (None,)*4
        odom = self.odom_stamp
        if odom is not None and now-odom > 250000000:
            odom = None
        self.motion_log.add((now,self._segment_id,state,t.index+1,t.tool,
                             self._last_pose_stamp,*(self._last_pose or (None,)*4),
                             *t.goal,t.remaining,t.cross,t.look,
                             self._last_vx,self._last_vy,self._last_wz,odom,
                             *((self.measured if odom else None) or (None,)*3),*wheels,
                             self.cloud_time.nanoseconds if self.cloud_time else None,
                             len(self.history_xy),self.motion_log.dropped))

    def cloud_cb(self, msg):
        self.cloud_time = self.scan_origin = self.compensated = None
        frame = 'base_link' if self.dense else 'body'
        if msg.header.frame_id != frame or not msg.data:
            self._cloud_error = f"期望 {frame}，收到 {msg.header.frame_id!r}，字节数={len(msg.data)}"
            return
        try:
            floor = solids = np.empty((0,2))
            if self.dense:
                points = read_points_numpy(msg,field_names=['x','y','z','intensity']).reshape(-1,4)
                if (not len(points) or not np.isfinite(points).all()
                        or not np.isin(points[:,3],(0.,1.,2.)).all()):
                    raise ValueError('invalid classified cloud')
                self.guard_xy = points[points[:,3]!=0,:2]
                if self.pilot:
                    floor = points[points[:,3]==0,:2]
                    solids = points[points[:,3]==1,:2]
            else:
                points = read_points_numpy(msg,field_names=["x","y","z"],skip_nans=True)
                self.guard_xy = project(points.reshape(-1,3),self.base_from_imu)
            self.cloud_time = rclpy.time.Time.from_msg(msg.header.stamp)
            if self.omni and (self.memory.ttl or self.pilot):
                self._pending_scans.append((self.cloud_time, self.guard_xy, floor, solids))
        except (ValueError,AssertionError,KeyError,TypeError) as exc:
            self._cloud_error = f"点云解析失败 {exc}"

    def _cloud_detail(self):
        if self.cloud_time is None:
            return f"{self.cloud_topic} {self._cloud_error}"
        age = (self.get_clock().now()-self.cloud_time).nanoseconds/1e6
        return f"{self.cloud_topic} age={age:.1f} ms 允许=[-50,350] ms"

    def _body_detail(self):
        return f"{body_detail(self.guard_xy)} {self._cloud_detail()}"

    def _hold(self, reason, diagnostic=None):
        self._publish_stop("LOCK")
        if self.global_frame == 'field':
            self._fault = self.is_paused = True
            if self.pilot and self.track:
                self.blocked_pub.publish(String(data=json.dumps(
                    dict(token=self._segment_id,leg=self.track.index,fault=reason))))
            detail = diagnostic() if diagnostic else ""
            last = self._position_text(self._last_pose) if self._last_pose is not None else "暂无"
            self.get_logger().error(
                f"[锁停] {reason} {detail} | 段={self._segment_id} 模式={self.mode} "
                f"最近有效 {self.global_frame}={last}，确认后重新下发目标")

    def _publish(self, vx: float, vy: float, wz: float):
        if not all(math.isfinite(v) for v in (vx,vy,wz)):
            self._hold("无效速度")
            return
        if self.guard and (vx or vy or wz):
            if not self._cloud_fresh():
                self._hold("障碍点云异常", self._cloud_detail)
                return
            points = self._sweep_points()
            if self.omni:
                vx, vy, wz = limit_exit(points, (vx,vy,wz))
            if self.pilot:
                issue = self.pilot.safe(self._last_pose,(vx,vy,wz),points)
                if issue == 'FIELD_BOUNDARY':
                    self._hold('预测外廓越过场地边界')
                    return
                if issue:
                    self._wait.begin((vx,vy,wz),self.cloud_time.nanoseconds,time.monotonic())
                    self._publish_stop('WAIT')
                    self.get_logger().info(f'等待局部通行 {issue}',throttle_duration_sec=.5)
                    return
            if blocked(points,vx,vy,wz):
                if inside_body(self.guard_xy):
                    self._hold("车身范围有障碍", self._body_detail)
                else:
                    self._wait.begin((vx,vy,wz),self.cloud_time.nanoseconds,time.monotonic())
                    self._publish_stop('WAIT')
                    self.get_logger().info("预测轨迹被占，短暂等待")
                return
        self._last_vx = float(vx)
        self._last_vy = float(vy)
        self._last_wz = float(wz)

        cmd = Twist()
        cmd.linear.x = self._last_vx
        cmd.linear.y = self._last_vy
        cmd.angular.z = self._last_wz
        self.cmd_pub.publish(cmd)
        self._record("TRACK")

    def _publish_stop(self, state="STOP"):
        if self.track is not None:
            self.track.stop()
            if self.pilot and self.pilot.detour:
                self.pilot.detour.stop()
        self._last_vx = self._last_vy = self._last_wz = 0.0
        self.cmd_pub.publish(Twist())
        self._record(state)

    def _log_telemetry(self, cur_x, cur_y, cur_z, cur_yaw):
        now = time.monotonic()
        if now - self._last_tel < 0.5:
            return
        self._last_tel = now

        parts = []
        if self.l_front:
            parts.append("🚫前左")
        elif self.r_front:
            parts.append("🚫前右")
        if self.left_obs:
            parts.append("🚫左")
        if self.right_obs:
            parts.append("🚫右")
        obs_str = " │ " + " ".join(parts) if parts else ""

        speed_str = (
            f" │ vx={self._last_vx:+.3f} "
            f"vy={self._last_vy:+.3f} "
            f"wz={self._last_wz:+.3f}"
        )

        if self.mode == Mode.ROTATE:
            err_yaw = norm_angle(self.target_yaw - cur_yaw)
            yaw_ok = "✅" if abs(err_yaw) < math.radians(
                self.yaw_deadband_deg) else "❌"
            self.get_logger().info(
                f"📡 [ROTATE] "
                f"err_yaw={math.degrees(err_yaw):+6.2f}°{yaw_ok}"
                f"{speed_str}"
                f"{obs_str}"
            )

        elif self.mode == Mode.LOS:
            err = compute_errors(
                cur_x, cur_y, cur_z, cur_yaw,
                self.target_x, self.target_y, self.target_z,
                self.path_yaw)
            x_ok = "✅" if abs(err.x) < self.los.x_deadband else "❌"
            y_ok = "✅" if abs(err.y) < self.los.y_deadband else "❌"
            z_ok = "✅" if abs(err.z) < self.z_deadband else "❌"
            yaw_ok = "✅" if abs(err.yaw) < self.los.yaw_deadband else "❌"
            self.get_logger().info(
                f"🔼 [LOS] gamma={math.degrees(self.los.last_gamma):+5.1f}° "
                f"err_x={err.x:+.3f}m{x_ok} "
                f"err_y={err.y:+.3f}m{y_ok} "
                f"err_z={err.z:+.3f}m{z_ok} "
                f"err_yaw={math.degrees(err.yaw):+6.2f}°{yaw_ok}"
                f"{speed_str}{obs_str}"
            )

        elif self.mode == Mode.ALIGN:
            err = compute_errors(
                cur_x, cur_y, cur_z, cur_yaw,
                self.target_x, self.target_y, self.target_z,
                self.path_yaw)
            y_ok = "✅" if abs(err.y) < self.los.y_deadband else "❌"
            z_ok = "✅" if abs(err.z) < self.z_deadband else "❌"
            yaw_ok = "✅" if abs(err.yaw) < self.los.yaw_deadband else "❌"
            self.get_logger().info(
                f"🎯 [ALIGN:{self._align_phase}] "
                f"err_y={err.y:+.3f}m{y_ok} "
                f"err_z={err.z:+.3f}m{z_ok} "
                f"err_yaw={math.degrees(err.yaw):+6.2f}°{yaw_ok}"
                f"{speed_str}{obs_str}"
            )

        elif self.mode == Mode.AVOID:
            err = compute_errors(
                cur_x, cur_y, cur_z, cur_yaw,
                self.target_x, self.target_y, self.target_z,
                self.path_yaw)
            x_ok = "✅" if abs(err.x) < self.los.x_deadband else "❌"
            y_ok = "✅" if abs(err.y) < self.los.y_deadband else "❌"
            z_ok = "✅" if abs(err.z) < self.z_deadband else "❌"
            yaw_ok = "✅" if abs(err.yaw) < self.los.yaw_deadband else "❌"
            self.get_logger().info(
                f"🚧 [AVOID] "
                f"err_x={err.x:+.3f}m{x_ok} "
                f"err_y={err.y:+.3f}m{y_ok} "
                f"err_z={err.z:+.3f}m{z_ok} "
                f"err_yaw={math.degrees(err.yaw):+6.2f}°{yaw_ok}"
                f"{speed_str}"
                f"{obs_str}"
            )

    def destroy_node(self) -> bool:
        if self.context.ok():
            self._publish_stop()
        if self.pilot:
            self.pilot.close()
        if self.motion_log is not None:
            self.motion_log.close()
        return super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = NavController()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()