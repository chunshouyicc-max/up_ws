#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
拓扑地图编辑器（唯一 UI）

- 拓扑编辑：按钮发布 /record_point 记录当前 TF 位姿，RViz /initialpose 记录节点
- 点位显示：选中节点显示 xyz + 欧拉角
- 当前位姿：订阅 TF (map->base_link) 实时显示 xyz + 欧拉角
- 仿真控制：位姿设置（发布 /sim_set_pose）、清空障碍物（发布 /clear_obstacle）
- RViz：发布 /topology_markers，绘制机器人轮廓 + ROI + 3D 拓扑标注
- TF：监听 map->base_link，不发布
"""

import os
import sys

import json
import math
import re
import subprocess
from typing import Dict, Set, Tuple

import yaml

import rclpy
from rclpy.node import Node
from tf2_ros import Buffer, TransformListener
import tf_transformations as tf_trans

from geometry_msgs.msg import Point, PoseStamped, PoseWithCovarianceStamped
from std_msgs.msg import String
from visualization_msgs.msg import Marker, MarkerArray

from PyQt5.QtWidgets import (
    QApplication, QWidget, QVBoxLayout, QHBoxLayout,
    QPushButton, QLabel, QListWidget, QComboBox,
    QGroupBox, QMessageBox, QDoubleSpinBox, QLineEdit,
    QFrame,
)
from PyQt5.QtCore import QTimer, Qt
from PyQt5.QtGui import QFont, QFontDatabase


class TopologyEditor(Node):
    """拓扑地图编辑器 + 仿真控制 UI"""

    MAP_FRAME = "map"
    BASE_FRAME = "base_link"

    JSON_PATH = os.path.join(
        os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))),
        "json",
        "topology_map.json",
    )

    YAML_PATH = os.path.join(
        os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))),
        "config",
        "nav_config.yaml",
    )

    # ---------- Topic ----------
    INITIALPOSE_TOPIC = "/initialpose"
    RECORD_POINT_TOPIC = "/record_point"
    NAV_GOAL_TOPIC = "/nav_goal_name"
    SIM_SET_POSE_TOPIC = "/sim_set_pose"
    CLEAR_OBSTACLE_TOPIC = "/clear_obstacle"

    # ---------- Marker ns/id（固定，避免 RViz 拖尾） ----------
    ROBOT_NS = "robot_body"
    ROBOT_ID = 0
    ROI_NS = [("roi_front", 0), ("roi_left", 0), ("roi_right", 0)]
    NODE_NS = "nodes"
    LABEL_NS = "labels"
    EDGE_NS = "edges"

    ROBOT_LENGTH, ROBOT_WIDTH = 0.95, 0.48
    MARKER_PERIOD_MS = 500
    JSON_REFRESH_MS = 500

    # base_link -> rslidar 静态 TF (硬编码)
    BASE2LIDAR = (0.34021, 0.0, 0.167)

    DEFAULT_FRONT_ROI = {"x_min": 0.2, "x_max": 2.0, "y_min": -0.8, "y_max": 0.8,
                         "z_min": -0.3, "z_max": 1.5}
    DEFAULT_SIDE_ROI = {"x_min": -0.8, "x_max": 0.8, "y_min": 0.3, "y_max": 1.5,
                        "z_min": -0.3, "z_max": 1.5}

    # ---- 只读数值框的样式（模仿 QDoubleSpinBox 的观感） ----
    READONLY_VAL_QSS = (
        "QLabel {"
        "  background: #f5f7f8;"
        "  border: 1px solid #c8ccce;"
        "  border-radius: 3px;"
        "  padding: 1px 6px;"
        "  color: #00695c;"
        "}"
    )
    READONLY_VAL_QSS_DIM = (
        "QLabel {"
        "  background: #f5f7f8;"
        "  border: 1px solid #c8ccce;"
        "  border-radius: 3px;"
        "  padding: 1px 6px;"
        "  color: #9e9e9e;"
        "}"
    )

    def __init__(self):
        super().__init__("topology_editor")

        # ---------- 拓扑数据 ----------
        self.nodes: Dict[str, Dict] = {}
        self.edges: Set[Tuple[str, str]] = set()
        os.makedirs(os.path.dirname(self.JSON_PATH), exist_ok=True)
        self._last_mtime = 0.0
        self._last_exists = False

        # ---------- TF ----------
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        # ---------- Publisher ----------
        self.nav_goal_pub = self.create_publisher(String, self.NAV_GOAL_TOPIC, 10)
        self.record_point_pub = self.create_publisher(String, self.RECORD_POINT_TOPIC, 10)
        self.sim_set_pose_pub = self.create_publisher(PoseStamped, self.SIM_SET_POSE_TOPIC, 10)
        self.clear_obstacle_pub = self.create_publisher(String, self.CLEAR_OBSTACLE_TOPIC, 10)
        self.marker_pub = self.create_publisher(MarkerArray, "/topology_markers", 10)

        # ---------- Subscriber ----------
        self.create_subscription(
            PoseWithCovarianceStamped, self.INITIALPOSE_TOPIC,
            self.cb_initialpose, 10,
        )

        # ---------- ROI 配置 ----------
        self._load_roi_config()

        # ---------- RViz ----------
        self.rviz_process = None
        self._rviz_connected = False

        # ---------- 字体 ----------
        self._setup_fonts()

        # ---------- Qt ----------
        self.app = QApplication.instance()
        if self.app is None:
            raise RuntimeError("QApplication 必须在 TopologyEditor 之前创建")

        self.window = QWidget()
        self.window.setWindowTitle("topology_editor")
        self.window.resize(560, 900)
        self.window.closeEvent = self._on_window_close

        self._setup_ui()
        self._setup_timers()

        # ---------- 初始加载 ----------
        self._load_from_json()
        self._update_file_state()
        self._refresh_ui()

        self.window.show()
        QTimer.singleShot(300, self.start_rviz)

        self.get_logger().info(
            f"✅ TopologyEditor 启动 | "
            f"base2lidar={self.base2lidar} | "
            f"front_roi={self.front_roi}"
        )

    # ================================================================
    # 字体
    # ================================================================
    def _setup_fonts(self):
        self.emoji_font = None
        font_id = QFontDatabase.addApplicationFont(
            "/usr/share/fonts/truetype/noto/NotoColorEmoji.ttf"
        )
        if font_id != -1:
            families = QFontDatabase.applicationFontFamilies(font_id)
            if families:
                self.emoji_font = QFont(families[0], 11)

        self.cn_font = QFont("WenQuanYi Micro Hei", 10)
        self.mono_font = self._pick_mono_font()

    def _pick_mono_font(self) -> QFont:
        candidates = [
            "DejaVu Sans Mono", "Noto Sans Mono", "Liberation Mono",
            "Ubuntu Mono", "WenQuanYi Micro Hei Mono",
            "WenQuanYi Zen Hei Mono", "Consolas", "Courier New",
        ]
        available = set(QFontDatabase().families())
        for name in candidates:
            if name in available:
                f = QFont(name, 10)
                f.setStyleHint(QFont.Monospace)
                f.setFixedPitch(True)
                return f
        f = QFont(self.cn_font)
        f.setStyleHint(QFont.Monospace)
        f.setFixedPitch(True)
        return f

    # ================================================================
    # ROI 配置
    # ================================================================
    def _load_roi_config(self):
        self.base2lidar = self.BASE2LIDAR

        try:
            with open(self.YAML_PATH, "r", encoding="utf-8") as f:
                cfg = yaml.safe_load(f)
            avd = cfg.get("AvoidController", {})
            x_cfg = avd.get("x", {})
            yaw_cfg = avd.get("yaw", {})

            self.front_roi = {
                "x_min": float(x_cfg.get("x_min", self.DEFAULT_FRONT_ROI["x_min"])),
                "x_max": float(x_cfg.get("x_max", self.DEFAULT_FRONT_ROI["x_max"])),
                "y_min": float(x_cfg.get("y_min", self.DEFAULT_FRONT_ROI["y_min"])),
                "y_max": float(x_cfg.get("y_max", self.DEFAULT_FRONT_ROI["y_max"])),
                "z_min": float(x_cfg.get("z_min", self.DEFAULT_FRONT_ROI["z_min"])),
                "z_max": float(x_cfg.get("z_max", self.DEFAULT_FRONT_ROI["z_max"])),
            }

            side_y_min = float(yaw_cfg.get("y_min", self.DEFAULT_SIDE_ROI["y_min"]))
            side_y_max = float(yaw_cfg.get("y_max", self.DEFAULT_SIDE_ROI["y_max"]))
            self.left_roi = {
                "x_min": float(yaw_cfg.get("x_min", self.DEFAULT_SIDE_ROI["x_min"])),
                "x_max": float(yaw_cfg.get("x_max", self.DEFAULT_SIDE_ROI["x_max"])),
                "y_min": side_y_min,
                "y_max": side_y_max,
                "z_min": float(yaw_cfg.get("z_min", self.DEFAULT_SIDE_ROI["z_min"])),
                "z_max": float(yaw_cfg.get("z_max", self.DEFAULT_SIDE_ROI["z_max"])),
            }
            self.right_roi = {
                "x_min": self.left_roi["x_min"],
                "x_max": self.left_roi["x_max"],
                "y_min": -side_y_max,
                "y_max": -side_y_min,
                "z_min": self.left_roi["z_min"],
                "z_max": self.left_roi["z_max"],
            }
        except Exception as e:
            self.get_logger().warn(f"加载 YAML 失败，用默认 ROI: {e}")
            self.front_roi = dict(self.DEFAULT_FRONT_ROI)
            self.left_roi = dict(self.DEFAULT_SIDE_ROI)
            self.right_roi = {
                "x_min": self.DEFAULT_SIDE_ROI["x_min"],
                "x_max": self.DEFAULT_SIDE_ROI["x_max"],
                "y_min": -self.DEFAULT_SIDE_ROI["y_max"],
                "y_max": -self.DEFAULT_SIDE_ROI["y_min"],
                "z_min": self.DEFAULT_SIDE_ROI["z_min"],
                "z_max": self.DEFAULT_SIDE_ROI["z_max"],
            }

    # ================================================================
    # 通用：构建一行“标签 + 数值框”的显示行
    # ================================================================
    def _make_readonly_row(self, specs, labels_width=52, val_width=96):
        """
        specs: [(key, label_text, unit_suffix), ...]
        返回 (h_layout, widgets_dict)
        widgets_dict[key] = QLabel（带边框、右对齐、等宽）
        """
        h = QHBoxLayout()
        h.setSpacing(4)

        widgets = {}
        for key, text, _unit in specs:
            lbl = QLabel(text)
            lbl.setFixedWidth(labels_width)
            lbl.setAlignment(Qt.AlignRight | Qt.AlignVCenter)
            h.addWidget(lbl)

            val = QLabel("—")
            val.setFont(self.mono_font)
            val.setAlignment(Qt.AlignRight | Qt.AlignVCenter)
            val.setFixedWidth(val_width)
            val.setStyleSheet(self.READONLY_VAL_QSS_DIM)
            h.addWidget(val)

            widgets[key] = val

        return h, widgets

    # ================================================================
    # UI
    # ================================================================
    def _setup_ui(self):
        layout = QVBoxLayout()
        layout.setSpacing(8)

        # ① 拓扑节点
        g1 = QGroupBox("① 拓扑节点 ")
        g1.setMinimumHeight(260)
        v1 = QVBoxLayout()

        h1 = QHBoxLayout()
        h1.setSpacing(8)
        h1.setContentsMargins(2, 2, 2, 8)

        lbl = QLabel("名称:")
        lbl.setFixedWidth(36)
        lbl.setAlignment(Qt.AlignRight | Qt.AlignVCenter)
        h1.addWidget(lbl)

        self.input_point_name = QLineEdit()
        self.input_point_name.setPlaceholderText("自定义点位名称")
        self.input_point_name.setClearButtonEnabled(True)
        self.input_point_name.setMinimumHeight(30)
        self.input_point_name.setText(self._generate_point_name())
        self._last_suggested_name = self.input_point_name.text()
        h1.addWidget(self.input_point_name, 1)

        self.btn_record_point = QPushButton("📍 记录点位")
        if self.emoji_font:
            self.btn_record_point.setFont(self.emoji_font)
        self.btn_record_point.setMinimumWidth(120)
        self.btn_record_point.setMinimumHeight(32)
        self.btn_record_point.setStyleSheet("text-align: center;")
        self.btn_record_point.clicked.connect(self._record_current_point)
        h1.addWidget(self.btn_record_point, 1)

        v1.addLayout(h1)

        sep = QFrame()
        sep.setFrameShape(QFrame.HLine)
        sep.setStyleSheet("color:#cccccc;")
        v1.addWidget(sep)

        self.node_list = QListWidget()
        self.node_list.itemClicked.connect(self._on_node_selected)
        v1.addWidget(self.node_list)

        # 节点信息标题
        self.node_name_label = QLabel("选中点：—")
        self.node_name_label.setStyleSheet("color:#555; font-weight:bold;")
        v1.addWidget(self.node_name_label)

        # 节点信息：两行（xyz / rpy），和 ⑥ 一样风格的“标签+数值框”
        h_xyz, self.node_info_xyz = self._make_readonly_row(
            [("x", "x:", "m"), ("y", "y:", "m"), ("z", "z:", "m")]
        )
        v1.addLayout(h_xyz)
        h_rpy, self.node_info_rpy = self._make_readonly_row(
            [("roll", "roll(°):", "°"), ("pitch", "pitch(°):", "°"), ("yaw", "yaw(°):", "°")]
        )
        v1.addLayout(h_rpy)

        self.btn_del_node = QPushButton("🗑️ 删除选中点")
        if self.emoji_font:
            self.btn_del_node.setFont(self.emoji_font)
        self.btn_del_node.clicked.connect(self._delete_selected_node)
        v1.addWidget(self.btn_del_node)
        g1.setLayout(v1)
        layout.addWidget(g1)

        # ② 连接拓扑边
        g2 = QGroupBox("② 连接拓扑边")
        h2 = QHBoxLayout()
        h2.setSpacing(4)

        lbl = QLabel("start:")
        lbl.setFixedWidth(30)
        lbl.setAlignment(Qt.AlignRight | Qt.AlignVCenter)
        h2.addWidget(lbl)

        self.combo_a = QComboBox()
        h2.addWidget(self.combo_a)

        lbl = QLabel("goal:")
        lbl.setFixedWidth(30)
        lbl.setAlignment(Qt.AlignRight | Qt.AlignVCenter)
        h2.addWidget(lbl)

        self.combo_b = QComboBox()
        h2.addWidget(self.combo_b)

        self.btn_add_edge = QPushButton("🔗 连接")
        if self.emoji_font:
            self.btn_add_edge.setFont(self.emoji_font)
        self.btn_add_edge.clicked.connect(self._add_selected_edge)
        h2.addWidget(self.btn_add_edge)

        g2.setLayout(h2)
        layout.addWidget(g2)

        # ③ 已有拓扑边
        g3 = QGroupBox("③ 已有拓扑边")
        g3.setMinimumHeight(140)
        v3 = QVBoxLayout()
        self.edge_list = QListWidget()
        v3.addWidget(self.edge_list)
        self.btn_del_edge = QPushButton("✂️ 删除选中边")
        if self.emoji_font:
            self.btn_del_edge.setFont(self.emoji_font)
        self.btn_del_edge.clicked.connect(self._delete_selected_edge)
        v3.addWidget(self.btn_del_edge)
        g3.setLayout(v3)
        layout.addWidget(g3)

        # ④ 导航控制
        g4 = QGroupBox("④ 导航控制 (发布 /nav_goal_name)")
        h4 = QHBoxLayout()
        h4.setSpacing(4)

        lbl = QLabel("目标点:")
        lbl.setFixedWidth(50)
        lbl.setAlignment(Qt.AlignRight | Qt.AlignVCenter)
        h4.addWidget(lbl)

        self.combo_goal = QComboBox()
        h4.addWidget(self.combo_goal)

        self.btn_nav = QPushButton("🚀 启动导航")
        if self.emoji_font:
            self.btn_nav.setFont(self.emoji_font)
        self.btn_nav.clicked.connect(self._send_nav_goal)
        h4.addWidget(self.btn_nav)

        g4.setLayout(h4)
        layout.addWidget(g4)

        # ⑤ 障碍物控制
        g5 = QGroupBox("⑤ 障碍物控制 (仿真)")
        h5 = QHBoxLayout()
        self.btn_clear_obstacle = QPushButton("🧹 清空障碍物")
        if self.emoji_font:
            self.btn_clear_obstacle.setFont(self.emoji_font)
        self.btn_clear_obstacle.clicked.connect(self._clear_obstacles)
        h5.addWidget(self.btn_clear_obstacle)
        g5.setLayout(h5)
        layout.addWidget(g5)

        # ⑥ 设置机器狗位姿（保持原样式：两行 spinbox）
        g6 = QGroupBox("⑥ 设置机器狗位姿 (3D 测试)")
        v6 = QVBoxLayout()

        # --- x y z ---
        h6a = QHBoxLayout()
        h6a.setSpacing(4)

        lbl = QLabel("x:")
        lbl.setFixedWidth(50)
        lbl.setAlignment(Qt.AlignRight | Qt.AlignVCenter)
        h6a.addWidget(lbl)

        self.input_x = QDoubleSpinBox()
        self.input_x.setRange(-1000.0, 1000.0)
        self.input_x.setDecimals(3)
        self.input_x.setSingleStep(0.1)
        self.input_x.setValue(0.0)
        self.input_x.setAlignment(Qt.AlignRight)
        self.input_x.setFont(self.mono_font)
        h6a.addWidget(self.input_x)

        lbl = QLabel("y:")
        lbl.setFixedWidth(50)
        lbl.setAlignment(Qt.AlignRight | Qt.AlignVCenter)
        h6a.addWidget(lbl)

        self.input_y = QDoubleSpinBox()
        self.input_y.setRange(-1000.0, 1000.0)
        self.input_y.setDecimals(3)
        self.input_y.setSingleStep(0.1)
        self.input_y.setValue(0.0)
        self.input_y.setAlignment(Qt.AlignRight)
        self.input_y.setFont(self.mono_font)
        h6a.addWidget(self.input_y)

        lbl = QLabel("z:")
        lbl.setFixedWidth(50)
        lbl.setAlignment(Qt.AlignRight | Qt.AlignVCenter)
        h6a.addWidget(lbl)

        self.input_z = QDoubleSpinBox()
        self.input_z.setRange(-100.0, 100.0)
        self.input_z.setDecimals(3)
        self.input_z.setSingleStep(0.1)
        self.input_z.setValue(0.0)
        self.input_z.setAlignment(Qt.AlignRight)
        self.input_z.setFont(self.mono_font)
        h6a.addWidget(self.input_z)

        v6.addLayout(h6a)

        # --- roll pitch yaw ---
        h6b = QHBoxLayout()
        h6b.setSpacing(4)

        lbl = QLabel("roll(°):")
        lbl.setFixedWidth(50)
        lbl.setAlignment(Qt.AlignRight | Qt.AlignVCenter)
        h6b.addWidget(lbl)

        self.input_roll = QDoubleSpinBox()
        self.input_roll.setRange(-180.0, 180.0)
        self.input_roll.setDecimals(2)
        self.input_roll.setSingleStep(1.0)
        self.input_roll.setValue(0.0)
        self.input_roll.setAlignment(Qt.AlignRight)
        self.input_roll.setFont(self.mono_font)
        h6b.addWidget(self.input_roll)

        lbl = QLabel("pitch(°):")
        lbl.setFixedWidth(50)
        lbl.setAlignment(Qt.AlignRight | Qt.AlignVCenter)
        h6b.addWidget(lbl)

        self.input_pitch = QDoubleSpinBox()
        self.input_pitch.setRange(-180.0, 180.0)
        self.input_pitch.setDecimals(2)
        self.input_pitch.setSingleStep(1.0)
        self.input_pitch.setValue(0.0)
        self.input_pitch.setAlignment(Qt.AlignRight)
        self.input_pitch.setFont(self.mono_font)
        h6b.addWidget(self.input_pitch)

        lbl = QLabel("yaw(°):")
        lbl.setFixedWidth(50)
        lbl.setAlignment(Qt.AlignRight | Qt.AlignVCenter)
        h6b.addWidget(lbl)

        self.input_yaw = QDoubleSpinBox()
        self.input_yaw.setRange(-180.0, 180.0)
        self.input_yaw.setDecimals(2)
        self.input_yaw.setSingleStep(1.0)
        self.input_yaw.setValue(0.0)
        self.input_yaw.setAlignment(Qt.AlignRight)
        self.input_yaw.setFont(self.mono_font)
        h6b.addWidget(self.input_yaw)

        v6.addLayout(h6b)

        h6c = QHBoxLayout()
        self.btn_apply_pose = QPushButton("✅ 应用位姿")
        if self.emoji_font:
            self.btn_apply_pose.setFont(self.emoji_font)
        self.btn_apply_pose.clicked.connect(self._apply_pose)
        h6c.addWidget(self.btn_apply_pose)

        self.btn_reset_pose = QPushButton("🔄 重置位姿")
        if self.emoji_font:
            self.btn_reset_pose.setFont(self.emoji_font)
        self.btn_reset_pose.clicked.connect(self._reset_pose)
        h6c.addWidget(self.btn_reset_pose)
        v6.addLayout(h6c)

        g6.setLayout(v6)
        layout.addWidget(g6)

        # ⑦ 当前位姿 (TF 实时) —— 与 ⑥ 同款排版：两行“标签+数值框”
        g7 = QGroupBox("⑦ 当前位姿 (TF map->base_link 实时)")
        v7 = QVBoxLayout()

        h7a, self.pose_xyz = self._make_readonly_row(
            [("x", "x:", "m"), ("y", "y:", "m"), ("z", "z:", "m")]
        )
        v7.addLayout(h7a)

        h7b, self.pose_rpy = self._make_readonly_row(
            [("roll", "roll(°):", "°"), ("pitch", "pitch(°):", "°"), ("yaw", "yaw(°):", "°")]
        )
        v7.addLayout(h7b)

        g7.setLayout(v7)
        layout.addWidget(g7)

        # 状态栏
        self.status_label = QLabel("状态：就绪")
        self.status_label.setWordWrap(True)
        layout.addWidget(self.status_label)

        # 退出
        self.btn_exit = QPushButton("🚪 退出")
        if self.emoji_font:
            self.btn_exit.setFont(self.emoji_font)
        self.btn_exit.clicked.connect(self.close)
        layout.addWidget(self.btn_exit)

        self.window.setLayout(layout)

    def _setup_timers(self):
        self.timer_ros = QTimer()
        self.timer_ros.timeout.connect(self._spin_ros)
        self.timer_ros.start(20)

        self.timer_rviz = QTimer()
        self.timer_rviz.timeout.connect(self._check_rviz)
        self.timer_rviz.start(500)

        self.timer_marker = QTimer()
        self.timer_marker.timeout.connect(self._publish_markers)
        self.timer_marker.start(self.MARKER_PERIOD_MS)

        self.timer_json = QTimer()
        self.timer_json.timeout.connect(self._check_json_change)
        self.timer_json.start(self.JSON_REFRESH_MS)

        self.timer_pose = QTimer()
        self.timer_pose.timeout.connect(self._update_pose_display)
        self.timer_pose.start(100)

    def _spin_ros(self):
        if rclpy.ok():
            try:
                rclpy.spin_once(self, timeout_sec=0.005)
            except Exception:
                pass

    # ================================================================
    # 仿真控制
    # ================================================================
    def _apply_pose(self):
        q = tf_trans.quaternion_from_euler(
            math.radians(self.input_roll.value()),
            math.radians(self.input_pitch.value()),
            math.radians(self.input_yaw.value()),
        )
        msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.MAP_FRAME
        msg.pose.position.x = self.input_x.value()
        msg.pose.position.y = self.input_y.value()
        msg.pose.position.z = self.input_z.value()
        msg.pose.orientation.x = q[0]
        msg.pose.orientation.y = q[1]
        msg.pose.orientation.z = q[2]
        msg.pose.orientation.w = q[3]
        self.sim_set_pose_pub.publish(msg)

        self.get_logger().info(
            f"🎮 发送 /sim_set_pose | "
            f"x={self.input_x.value():.3f} "
            f"y={self.input_y.value():.3f} "
            f"z={self.input_z.value():.3f} | "
            f"roll={self.input_roll.value():+.2f}° "
            f"pitch={self.input_pitch.value():+.2f}° "
            f"yaw={self.input_yaw.value():+.2f}°"
        )
        self.status_label.setText(
            f"状态：位姿已发送 "
            f"({self.input_x.value():.2f}, {self.input_y.value():.2f}, {self.input_z.value():.2f})"
        )

    def _reset_pose(self):
        self.input_x.setValue(0.0)
        self.input_y.setValue(0.0)
        self.input_z.setValue(0.0)
        self.input_roll.setValue(0.0)
        self.input_pitch.setValue(0.0)
        self.input_yaw.setValue(0.0)
        self._apply_pose()
        self.status_label.setText("状态：位姿已重置")

    def _clear_obstacles(self):
        msg = String()
        msg.data = "clear"
        self.clear_obstacle_pub.publish(msg)
        self.get_logger().info("🗑️ 发布 /clear_obstacle")
        self.status_label.setText("状态：🗑️ 已请求清空障碍物")

    # ================================================================
    # 拓扑：JSON 读写
    # ================================================================
    def _update_file_state(self):
        self._last_exists = os.path.exists(self.JSON_PATH)
        self._last_mtime = os.path.getmtime(self.JSON_PATH) if self._last_exists else 0.0

    def _check_json_change(self):
        cur_exists = os.path.exists(self.JSON_PATH)

        if not cur_exists and self._last_exists:
            self._last_exists = False
            self._last_mtime = 0.0
            self.nodes.clear()
            self.edges.clear()
            self._refresh_ui()
            self.get_logger().info("📁 JSON 已删除，数据清空")
            return

        if cur_exists and not self._last_exists:
            self._last_exists = True
            self._last_mtime = os.path.getmtime(self.JSON_PATH)
            self._load_from_json()
            self._refresh_ui()
            self.get_logger().info(f"📄 JSON 已恢复，加载 {len(self.nodes)} 个节点")
            return

        if cur_exists and self._last_exists:
            cur_mtime = os.path.getmtime(self.JSON_PATH)
            if cur_mtime != self._last_mtime:
                self._last_mtime = cur_mtime
                self._load_from_json()
                self._refresh_ui()
                self.get_logger().info(f"🔄 JSON 已变化，加载 {len(self.nodes)} 个节点")

    def _load_from_json(self):
        try:
            if not os.path.exists(self.JSON_PATH) or os.path.getsize(self.JSON_PATH) == 0:
                self.nodes.clear()
                self.edges.clear()
                return

            with open(self.JSON_PATH, "r", encoding="utf-8") as f:
                data = json.load(f)

            self.nodes.clear()
            self.edges.clear()

            for name, attrs in data.get("nodes", {}).items():
                pos = attrs.get("position", {})
                ori = attrs.get("orientation", {})
                self.nodes[name] = {
                    "x": pos.get("x", 0.0), "y": pos.get("y", 0.0), "z": pos.get("z", 0.0),
                    "ox": ori.get("x", 0.0), "oy": ori.get("y", 0.0),
                    "oz": ori.get("z", 0.0), "ow": ori.get("w", 1.0),
                }

            for edge in data.get("edges", []):
                n1, n2 = edge.get("from"), edge.get("to")
                if n1 and n2:
                    a, b = (n1, n2) if n1 < n2 else (n2, n1)
                    self.edges.add((a, b))

        except Exception as e:
            self.get_logger().error(f"加载 JSON 失败: {e}")
            self.nodes.clear()
            self.edges.clear()

    def _save_to_json(self):
        try:
            data = {"nodes": {}, "edges": []}

            for name, attrs in self.nodes.items():
                data["nodes"][name] = {
                    "position": {"x": attrs["x"], "y": attrs["y"], "z": attrs.get("z", 0.0)},
                    "orientation": {
                        "x": attrs.get("ox", 0.0), "y": attrs.get("oy", 0.0),
                        "z": attrs.get("oz", 0.0), "w": attrs.get("ow", 1.0),
                    },
                }

            for n1, n2 in self.edges:
                p1, p2 = self.nodes.get(n1, {}), self.nodes.get(n2, {})
                if p1 and p2:
                    dx = p1["x"] - p2["x"]
                    dy = p1["y"] - p2["y"]
                    dz = p1.get("z", 0.0) - p2.get("z", 0.0)
                    cost = math.sqrt(dx * dx + dy * dy + dz * dz)
                else:
                    cost = 1.0
                data["edges"].append({"from": n1, "to": n2, "cost": cost})

            with open(self.JSON_PATH, "w", encoding="utf-8") as f:
                json.dump(data, f, indent=2)

            self._update_file_state()

        except Exception as e:
            self.get_logger().error(f"保存 JSON 失败: {e}")

    # ================================================================
    # 拓扑：回调 / 操作
    # ================================================================
    def cb_initialpose(self, msg: PoseWithCovarianceStamped):
        name = self._generate_point_name()
        pose = msg.pose.pose

        self.nodes[name] = {
            "x": pose.position.x, "y": pose.position.y, "z": pose.position.z,
            "ox": pose.orientation.x, "oy": pose.orientation.y,
            "oz": pose.orientation.z, "ow": pose.orientation.w,
        }

        self._save_to_json()
        self._refresh_ui()
        self.get_logger().info(f"📌 记录节点: {name}")
        self.status_label.setText(f"状态：已记录 {name}")

    def _generate_point_name(self) -> str:
        max_id = 0
        for name in self.nodes:
            m = re.match(r"^Point(\d+)$", name)
            if m:
                max_id = max(max_id, int(m.group(1)))
        return f"Point{max_id + 1}"

    def _get_current_pose(self):
        try:
            t = self.tf_buffer.lookup_transform(
                self.MAP_FRAME, self.BASE_FRAME, rclpy.time.Time())
        except Exception:
            return None
        p = t.transform.translation
        roll, pitch, yaw = tf_trans.euler_from_quaternion([
            t.transform.rotation.x, t.transform.rotation.y,
            t.transform.rotation.z, t.transform.rotation.w,
        ])
        return p.x, p.y, p.z, roll, pitch, yaw

    def _fill_pose_row(self, xyz_widgets, rpy_widgets, values, ok=True):
        """
        values: dict 或 None。
        key: x,y,z,roll,pitch,yaw
        """
        qss = self.READONLY_VAL_QSS if ok else self.READONLY_VAL_QSS_DIM

        def _fmt(key, nd):
            v = values.get(key) if values else None
            return "—" if v is None else f"{v:+.{nd}f}"

        for key, w in xyz_widgets.items():
            w.setText(_fmt(key, 3))
            w.setStyleSheet(qss)
        for key, w in rpy_widgets.items():
            w.setText(_fmt(key, 1))
            w.setStyleSheet(qss)

    def _update_pose_display(self):
        """实时刷新当前位姿（两行，等宽，带框）。"""
        pose = self._get_current_pose()
        if pose is None:
            self._fill_pose_row(self.pose_xyz, self.pose_rpy, None, ok=False)
            return
        x, y, z, roll, pitch, yaw = pose
        values = {
            "x": x, "y": y, "z": z,
            "roll": math.degrees(roll),
            "pitch": math.degrees(pitch),
            "yaw": math.degrees(yaw),
        }
        self._fill_pose_row(self.pose_xyz, self.pose_rpy, values, ok=True)

    def _record_current_point(self):
        name = self.input_point_name.text().strip()
        if not name:
            QMessageBox.warning(self.window, "提示", "请输入点位名称")
            return
        if name in self.nodes:
            QMessageBox.warning(self.window, "提示", f"节点 {name} 已存在")
            return
        if self.record_point_pub.get_subscription_count() == 0:
            QMessageBox.warning(
                self.window, "提示",
                "无订阅者监听 /record_point\n请先启动 topology_graph 节点")
            return

        pose = self._get_current_pose()
        if pose is None:
            QMessageBox.warning(
                self.window, "提示", "TF 不可用: 无法获取 map->base_link 当前位姿")
            return
        x, y, z, _, _, yaw = pose

        msg = String()
        msg.data = name
        self.record_point_pub.publish(msg)

        deg = math.degrees(yaw)
        self.get_logger().info(
            f"📍 发布 /record_point: '{name}' | "
            f"x={x:.3f} y={y:.3f} z={z:.3f} yaw={deg:+.1f}°"
        )
        self.status_label.setText(
            f"状态：📍 已请求记录 '{name}' "
            f"({x:.2f}, {y:.2f}, {z:.2f}, {deg:.0f}°)"
        )

        suggestion = self._generate_point_name()
        self.input_point_name.setText(suggestion)
        self._last_suggested_name = suggestion

    def _on_node_selected(self, item):
        name = item.text()
        self.combo_a.setCurrentText(name)
        self.combo_b.setCurrentText(name)
        self._show_node_info(name)

    def _show_node_info(self, name: str):
        d = self.nodes.get(name)
        if not d:
            self.node_name_label.setText("选中点：—")
            self._fill_pose_row(self.node_info_xyz, self.node_info_rpy, None, ok=False)
            return
        roll, pitch, yaw = tf_trans.euler_from_quaternion([
            d.get("ox", 0.0), d.get("oy", 0.0),
            d.get("oz", 0.0), d.get("ow", 1.0),
        ])
        self.node_name_label.setText(f"选中点：{name}")
        values = {
            "x": d["x"], "y": d["y"], "z": d.get("z", 0.0),
            "roll": math.degrees(roll),
            "pitch": math.degrees(pitch),
            "yaw": math.degrees(yaw),
        }
        self._fill_pose_row(self.node_info_xyz, self.node_info_rpy, values, ok=True)

    def _delete_selected_node(self):
        item = self.node_list.currentItem()
        if not item:
            QMessageBox.warning(self.window, "提示", "请先选择一个节点")
            return
        name = item.text()

        for e in [e for e in self.edges if name in e]:
            self.edges.remove(e)
        del self.nodes[name]

        self._save_to_json()
        self._refresh_ui()
        self.get_logger().info(f"🗑️ 删除节点: {name}")

    def _add_selected_edge(self):
        n1 = self.combo_a.currentText()
        n2 = self.combo_b.currentText()
        if not n1 or not n2:
            QMessageBox.warning(self.window, "提示", "请选择两个节点")
            return
        if n1 == n2:
            QMessageBox.warning(self.window, "提示", "不能连接自己")
            return

        a, b = (n1, n2) if n1 < n2 else (n2, n1)
        if (a, b) in self.edges:
            QMessageBox.warning(self.window, "提示", "这条边已存在")
            return

        self.edges.add((a, b))
        self._save_to_json()
        self._refresh_ui()
        self.get_logger().info(f"🔗 连边: {n1} <-> {n2}")

    def _delete_selected_edge(self):
        item = self.edge_list.currentItem()
        if not item:
            QMessageBox.warning(self.window, "提示", "请先选择一条边")
            return
        parts = item.text().split(" <-> ")
        if len(parts) != 2:
            return
        n1, n2 = parts[0].strip(), parts[1].strip()
        a, b = (n1, n2) if n1 < n2 else (n2, n1)
        if (a, b) in self.edges:
            self.edges.remove((a, b))
        self._save_to_json()
        self._refresh_ui()
        self.get_logger().info(f"🗑️ 删边: {n1} <-> {n2}")

    def _send_nav_goal(self):
        name = self.combo_goal.currentText()
        if not name:
            QMessageBox.warning(self.window, "提示", "请选择目标点")
            return
        if name not in self.nodes:
            QMessageBox.warning(self.window, "提示", f"节点 {name} 不存在")
            return

        msg = String()
        msg.data = name
        self.nav_goal_pub.publish(msg)
        self.status_label.setText(f"状态：🚀 已发布导航目标 {name}")
        self.get_logger().info(f"🚀 发布 /nav_goal_name: {name}")

    # ================================================================
    # UI 刷新
    # ================================================================
    def _refresh_ui(self):
        names = sorted(self.nodes.keys())

        self.node_list.clear()
        for name in names:
            self.node_list.addItem(name)

        cur_a, cur_b = self.combo_a.currentText(), self.combo_b.currentText()
        self.combo_a.clear()
        self.combo_b.clear()
        for name in names:
            self.combo_a.addItem(name)
            self.combo_b.addItem(name)
        if cur_a in names:
            self.combo_a.setCurrentText(cur_a)
        if cur_b in names:
            self.combo_b.setCurrentText(cur_b)

        cur_goal = self.combo_goal.currentText()
        self.combo_goal.clear()
        for name in names:
            self.combo_goal.addItem(name)
        if cur_goal in names:
            self.combo_goal.setCurrentText(cur_goal)

        self.edge_list.clear()
        for n1, n2 in sorted(self.edges):
            self.edge_list.addItem(f"{n1} <-> {n2}")

        cur = self.input_point_name.text().strip()
        if not cur or cur == self._last_suggested_name:
            suggestion = self._generate_point_name()
            self.input_point_name.setText(suggestion)
            self._last_suggested_name = suggestion

        # 节点信息复位
        self.node_name_label.setText("选中点：—")
        self._fill_pose_row(self.node_info_xyz, self.node_info_rpy, None, ok=False)

        self.status_label.setText(f"状态：{len(names)} 个节点，{len(self.edges)} 条边")

    # ================================================================
    # Marker 发布
    # ================================================================
    def _publish_markers(self):
        if not rclpy.ok():
            return

        stamp = self.get_clock().now().to_msg()
        markers = MarkerArray()

        dm = Marker()
        dm.header.frame_id = self.MAP_FRAME
        dm.header.stamp = stamp
        dm.action = Marker.DELETEALL
        markers.markers.append(dm)

        markers.markers.append(self._robot_marker(stamp))
        rois = [self.front_roi, self.left_roi, self.right_roi]
        colors = [(1.0, 0.2, 0.2), (0.2, 1.0, 0.2), (0.2, 0.2, 1.0)]
        for (ns, mid), roi, rgb in zip(self.ROI_NS, rois, colors):
            markers.markers.append(self._roi_marker(ns, mid, roi, rgb, stamp))

        for idx, name in enumerate(sorted(self.nodes.keys())):
            d = self.nodes[name]
            x, y = d["x"], d["y"]
            z = d.get("z", 0.0)

            m = Marker()
            m.header.frame_id = self.MAP_FRAME
            m.header.stamp = stamp
            m.ns = self.NODE_NS
            m.id = idx
            m.type = Marker.SPHERE
            m.action = Marker.ADD
            m.pose.position.x = x
            m.pose.position.y = y
            m.pose.position.z = z
            m.pose.orientation.w = 1.0
            m.scale.x = m.scale.y = m.scale.z = 0.25
            m.color.a = 1.0
            m.color.r, m.color.g, m.color.b = 0.0, 0.8, 1.0
            markers.markers.append(m)

            t = Marker()
            t.header.frame_id = self.MAP_FRAME
            t.header.stamp = stamp
            t.ns = self.LABEL_NS
            t.id = 1000 + idx
            t.type = Marker.TEXT_VIEW_FACING
            t.action = Marker.ADD
            t.pose.position.x = x
            t.pose.position.y = y
            t.pose.position.z = z + 0.35
            t.pose.orientation.w = 1.0
            t.scale.z = 0.3
            t.color.a = 1.0
            t.color.r = t.color.g = t.color.b = 1.0
            t.text = name
            markers.markers.append(t)

        for idx in range(len(self.nodes), 200):
            markers.markers.append(self._delete_marker(self.NODE_NS, idx, stamp))
            markers.markers.append(self._delete_marker(self.LABEL_NS, 1000 + idx, stamp))

        markers.markers.append(self._edge_marker(stamp))

        self.marker_pub.publish(markers)

    def _robot_marker(self, stamp) -> Marker:
        m = Marker()
        m.header.frame_id = self.BASE_FRAME
        m.header.stamp = stamp
        m.ns = self.ROBOT_NS
        m.id = self.ROBOT_ID
        m.type = Marker.LINE_STRIP
        m.action = Marker.ADD
        m.pose.orientation.w = 1.0
        m.scale.x = 0.04
        m.color.r, m.color.g, m.color.b, m.color.a = 0.5, 0.8, 1.0, 1.0

        hl, hw = self.ROBOT_LENGTH / 2, self.ROBOT_WIDTH / 2
        for x, y in [(hl, hw), (hl, -hw), (-hl, -hw), (-hl, hw), (hl, hw)]:
            m.points.append(Point(x=float(x), y=float(y), z=0.0))
        return m

    def _roi_marker(self, ns, mid, roi, rgb, stamp) -> Marker:
        m = Marker()
        m.header.frame_id = self.BASE_FRAME
        m.header.stamp = stamp
        m.ns = ns
        m.id = mid
        m.type = Marker.LINE_STRIP
        m.action = Marker.ADD
        m.pose.orientation.w = 1.0
        m.scale.x = 0.02
        m.color.r, m.color.g, m.color.b, m.color.a = rgb[0], rgb[1], rgb[2], 1.0

        bx, by, bz = self.base2lidar
        x0, x1 = roi["x_min"] + bx, roi["x_max"] + bx
        y0, y1 = roi["y_min"] + by, roi["y_max"] + by
        z0, z1 = roi["z_min"] + bz, roi["z_max"] + bz

        verts = [
            (x0, y0, z0), (x1, y0, z0), (x1, y1, z0), (x0, y1, z0), (x0, y0, z0),
            (x0, y0, z1), (x1, y0, z1), (x1, y1, z1), (x0, y1, z1), (x0, y0, z1),
            (x1, y0, z1), (x1, y0, z0), (x1, y1, z0), (x1, y1, z1),
            (x0, y1, z1), (x0, y1, z0),
        ]
        for x, y, z in verts:
            m.points.append(Point(x=float(x), y=float(y), z=float(z)))
        return m

    def _edge_marker(self, stamp) -> Marker:
        m = Marker()
        m.header.frame_id = self.MAP_FRAME
        m.header.stamp = stamp
        m.ns = self.EDGE_NS
        m.id = 0
        m.type = Marker.LINE_LIST
        m.action = Marker.ADD
        m.pose.orientation.w = 1.0
        m.scale.x = 0.05
        m.color.r, m.color.g, m.color.b, m.color.a = 1.0, 1.0, 0.0, 1.0

        for n1, n2 in self.edges:
            p1 = self.nodes.get(n1)
            p2 = self.nodes.get(n2)
            if p1 and p2:
                m.points.append(Point(x=p1["x"], y=p1["y"], z=p1.get("z", 0.0)))
                m.points.append(Point(x=p2["x"], y=p2["y"], z=p2.get("z", 0.0)))
        return m

    @staticmethod
    def _delete_marker(ns, mid, stamp) -> Marker:
        m = Marker()
        m.header.frame_id = TopologyEditor.MAP_FRAME
        m.header.stamp = stamp
        m.ns = ns
        m.id = mid
        m.action = Marker.DELETE
        return m

    # ================================================================
    # RViz
    # ================================================================
    def start_rviz(self):
        if self.rviz_process and self.rviz_process.poll() is None:
            return
        try:
            self.rviz_process = subprocess.Popen(["rviz2"])
            self.get_logger().info("✅ RViz2 已启动")
        except Exception as e:
            self.rviz_process = None
            self.get_logger().error(f"❌ RViz2 启动失败: {e}")

    def _check_rviz(self):
        if not rclpy.ok():
            return
        connected = self.marker_pub.get_subscription_count() > 0
        if connected != self._rviz_connected:
            self._rviz_connected = connected
            self.status_label.setText("状态：RViz 已连接" if connected else "状态：等待 RViz 连接")
            self.get_logger().info("✅ RViz 已连接" if connected else "❌ RViz 已断开")

    # ================================================================
    # 关闭
    # ================================================================
    def _on_window_close(self, event):
        self.close()
        event.accept()

    def close(self):
        self.get_logger().info("关闭 TopologyEditor")
        for t in (self.timer_ros, self.timer_rviz, self.timer_marker,
                  self.timer_json, self.timer_pose):
            try:
                t.stop()
            except Exception:
                pass

        if self.rviz_process and self.rviz_process.poll() is None:
            try:
                self.rviz_process.terminate()
                self.rviz_process.wait(timeout=2)
            except Exception:
                try:
                    self.rviz_process.kill()
                except Exception:
                    pass
        self.rviz_process = None

        try:
            self.destroy_node()
        except Exception:
            pass
        try:
            self.window.close()
        except Exception:
            pass
        try:
            self.app.quit()
        except Exception:
            pass


# ================================================================
# main
# ================================================================
def main(args=None):
    QApplication.setAttribute(Qt.AA_EnableHighDpiScaling, True)
    QApplication.setAttribute(Qt.AA_UseHighDpiPixmaps, True)
    if hasattr(QApplication, "setHighDpiScaleFactorRoundingPolicy"):
        QApplication.setHighDpiScaleFactorRoundingPolicy(
            Qt.HighDpiScaleFactorRoundingPolicy.PassThrough
        )

    rclpy.init(args=args)
    app = QApplication(sys.argv)
    app.setFont(QFont("WenQuanYi Micro Hei", 10))

    editor = None
    exit_code = 0
    try:
        editor = TopologyEditor()
        exit_code = app.exec_()
    except KeyboardInterrupt:
        exit_code = 0
    except Exception as e:
        print(f"❌ 异常: {e}")
        exit_code = 1
    finally:
        if editor:
            editor.close()
        if rclpy.ok():
            rclpy.shutdown()

    sys.exit(exit_code)


if __name__ == "__main__":
    main()