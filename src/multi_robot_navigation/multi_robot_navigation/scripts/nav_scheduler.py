#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import math
from copy import deepcopy
from rclpy.time import Time

import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, String
from nav_msgs.msg import Path
from tf2_ros import Buffer, TransformListener

from multi_robot_navigation.topology.topology_graph_data import TopologyGraphData
from multi_robot_navigation.topology.topology_planner import TopologyPlanner
from multi_robot_navigation.utils.nav_protocol import segment_id
from multi_robot_navigation.core.route import groups
from multi_robot_navigation.utils.tf_utils import get_current_pose


class NavScheduler(Node):
    def __init__(self, graph_data: TopologyGraphData):
        super().__init__('nav_scheduler')
        self.global_frame = self.declare_parameter('global_frame', 'map').value
        self.omni = self.declare_parameter('omni', False).value
        self.tf_timeout = self.declare_parameter('tf_timeout', 0.0).value
        self.planner = TopologyPlanner(graph_data, self.global_frame)

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.path_segments = []
        self.current_index = 0
        self.is_navigating = False
        self.task_name = ""

        self._last_stamp_ns = 0
        self._expected = ""
        self._stop_id = ""
        self._pending_goal = ""

        self.nav_path_pub = self.create_publisher(Path, '/nav_path', 10)
        self.global_plan_pub = self.create_publisher(Path, '/global_plan', 1)
        self.nav_complete_pub = self.create_publisher(String, '/navigation_complete', 10)

        self.create_subscription(String, '/nav_goal_name', self.cb_nav_goal_name, 10)
        self.create_subscription(String, '/nav_stopped', self.cb_stopped, 10)
        self.create_subscription(String, '/nav_cancel', self.cancel, 10)
        self.create_subscription(String, '/nav_complete', self.cb_nav_complete, 10)

        if self.global_frame == 'field':
            self.ready_pub = self.create_publisher(Bool,'/br/planner_ready',1)
            self.create_timer(.1, self.report_ready)
        self.get_logger().info('🚀 NavScheduler 已启动')

    def report_ready(self):
        pose = get_current_pose(self.tf_buffer,map_frame=self.global_frame,timeout_seconds=0.)
        ok = False
        if pose is not None:
            age = (self.get_clock().now()-Time.from_msg(pose.header.stamp)).nanoseconds*1e-9
            ok = -.05 <= age <= self.tf_timeout
        self.ready_pub.publish(Bool(data=ok))

    def cancel(self, msg):
        self.is_navigating = False
        self.path_segments.clear()
        self._expected = self._pending_goal = self.task_name = ""
        self.current_index = 0
        stop = Path()
        stop.header.frame_id = self.global_frame
        self._stop_id = self._stamp(stop)
        self.nav_path_pub.publish(stop)

    def cb_nav_goal_name(self, msg: String):
        goal = msg.data.strip()
        if not goal:
            return

        if self.is_navigating or self._stop_id:
            # Invalidate all old completions before requesting stop. Same writer
            # and topic keep stop ordered after any already dispatched path.
            self.is_navigating = False
            self.path_segments.clear()
            self.current_index = 0
            self.task_name = ""
            self._expected = ""
            self._pending_goal = goal
            stop = Path()
            stop.header.frame_id = self.global_frame
            self._stop_id = self._stamp(stop)
            self.nav_path_pub.publish(stop)
            self.get_logger().info(f'等待控制器终止旧段，下一目标 {goal}')
            return
        self._plan(goal)

    def cb_stopped(self, msg: String):
        if not self._stop_id or msg.data != self._stop_id:
            return
        goal = self._pending_goal
        self._pending_goal = self._stop_id = ""
        if goal:
            self._plan(goal, restarting=True)

    def _plan(self, goal, restarting=False):
        self.get_logger().info(f'🎯 目标: {goal}')

        pose = get_current_pose(self.tf_buffer, map_frame=self.global_frame, timeout_seconds=0.)
        if pose is not None and self.tf_timeout > 0:
            age = (self.get_clock().now() - Time.from_msg(pose.header.stamp)).nanoseconds * 1e-9
            if not -0.05 <= age <= self.tf_timeout:
                pose = None
        if pose is None:
            self.get_logger().error('❌ 无位姿')
            return

        try:
            path_msg, goal_names = self.planner.plan(goal, pose)
        except Exception as e:
            self.get_logger().error(f'❌ 规划失败: {e}')
            return

        if path_msg is None or len(path_msg.poses) < 2 or not goal_names:
            self.get_logger().error('❌ 空路径')
            return

        if self.omni and self.global_frame == 'field':
            # Field planner appends a duplicate goal for legacy final rotation.
            if len(path_msg.poses) > 2:
                path_msg.poses.pop()
                goal_names = goal_names[:-1]
            path_msg.poses[0] = pose
        elif restarting or self.global_frame == 'field':
            # Planner's first point is a heading anchor, not a destination.
            # Keep all actual waypoints and the final orientation segment.
            if len(path_msg.poses) == 2:
                target = path_msg.poses[0].pose.position
                here = pose.pose.position
                if math.hypot(target.x - here.x, target.y - here.y) >= 1e-6:
                    path_msg.poses.insert(0, pose)
            else:
                path_msg.poses[0] = pose
        self.task_name = goal
        self.global_plan_pub.publish(path_msg)

        # 打印路径节点名序列（按 poses 坐标反查）
        names = []
        all_nodes = self.planner.graph.get_all_nodes()
        for p in path_msg.poses:
            x, y = p.pose.position.x, p.pose.position.y
            for n in all_nodes:
                np_ = self.planner.graph.get_node_pose(n)['position']
                if abs(np_['x'] - x) < 1e-6 and abs(np_['y'] - y) < 1e-6:
                    names.append(n)
                    break
        # 去掉末尾重复（朝向对齐段）
        display = []
        for n in names:
            if not display or display[-1] != n:
                display.append(n)
        self.get_logger().info(f'🧭 路径: {" -> ".join(display)}')

        # BR 按需要停车的节点分组，旧控制器保留单点转向和两点直线。
        poses = path_msg.poses
        self.path_segments = []
        if self.omni and self.global_frame == 'field':
            targets = [self.planner.graph.get_node_pose(name) for name in goal_names]
            positions = [p.pose.position for p in poses]
            try:
                for first, last in groups(positions, targets):
                    self.path_segments.append(Path(header=path_msg.header,
                                                   poses=poses[first:last+1]))
            except ValueError as exc:
                self.get_logger().error(str(exc))
                self.path_segments.clear()
                return
        else:
            for i in range(len(poses) - 1):
                p1 = poses[i]
                p2 = poses[i + 1]
                dx = p2.pose.position.x - p1.pose.position.x
                dy = p2.pose.position.y - p1.pose.position.y
                if not self.omni and math.hypot(dx, dy) < 1e-6:
                    self.path_segments.append(
                        self._make_segment_1p(path_msg.header, p2))
                else:
                    self.path_segments.append(
                        self._make_segment_2p(path_msg.header, p1, p2))

        self.current_index = 0
        self.is_navigating = True
        self._send_next()

    def cb_nav_complete(self, msg: String):
        if not self.is_navigating or not self._expected or msg.data != self._expected:
            return
        self._expected = ""
        self.current_index += 1

        if self.current_index >= len(self.path_segments):
            self.is_navigating = False
            self.get_logger().info(f'🎉 导航完成: {self.task_name}')
            self.nav_complete_pub.publish(String(data=self.task_name))
        else:
            self._send_next()

    def _make_segment_1p(self, header, pose) -> Path:
        """1 个 pose 的段 (原地旋转)。"""
        seg = Path()
        seg.header = header
        seg.poses = [pose]
        return seg

    def _make_segment_2p(self, header, pose1, pose2) -> Path:
        """2 个 pose 的段 (直线)。"""
        seg = Path()
        seg.header = header
        seg.poses = [pose1, pose2]
        return seg

    def _stamp(self, path):
        # Ensure uniqueness even for multiple dispatches in one ROS clock tick.
        self._last_stamp_ns = max(self.get_clock().now().nanoseconds,
                                  self._last_stamp_ns + 1)
        path.header.stamp = Time(nanoseconds=self._last_stamp_ns).to_msg()
        return segment_id(path)

    def _send_next(self):
        if self.current_index >= len(self.path_segments):
            return
        seg = deepcopy(self.path_segments[self.current_index])
        self._expected = self._stamp(seg)
        self.nav_path_pub.publish(seg)
        self.get_logger().info(
            f'📤 发送段 {self.current_index + 1}/{len(self.path_segments)} ')


def main(args=None):
    rclpy.init(args=args)
    import os
    path = os.environ.get('BR_TOPOLOGY')
    node = NavScheduler(TopologyGraphData(path, read_only=bool(path)))
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()