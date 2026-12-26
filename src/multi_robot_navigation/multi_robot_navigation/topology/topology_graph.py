#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""拓扑图 ROS 节点 - 负责 ROS 通信和图数据维护"""

import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener
from typing import Optional

from multi_robot_navigation.utils.tf_utils import get_current_pose
from multi_robot_navigation.topology.topology_graph_data import TopologyGraphData


class TopologyGraphNode(Node):
    def __init__(self, graph_data: Optional[TopologyGraphData] = None):
        super().__init__('topology_graph')

        # 支持外部传入 graph_data，内部自动定时同步
        self.data = graph_data if graph_data is not None else TopologyGraphData()

        # TF
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        # 订阅
        self.create_subscription(String, '/record_point', self.cb_record_point, 10)
        self.create_subscription(String, '/delete_point', self.cb_delete_point, 10)
        self.create_subscription(String, '/add_edge', self.cb_add_edge, 10)
        self.create_subscription(String, '/remove_edge', self.cb_remove_edge, 10)

        self.get_logger().info(f"🚀 TopologyGraphNode 已启动")

    def cb_record_point(self, msg: String):
        name = msg.data.strip()
        if not name:
            self.get_logger().error("❌ 名称为空")
            return
        pose = get_current_pose(self.tf_buffer)
        if pose is None:
            self.get_logger().error("❌ 获取位置失败")
            return
        if self.data.add_node(name, pose.pose):
            self.get_logger().info(f"✅ 记录: {name}")
        else:
            self.get_logger().error(f"❌ 已存在: {name}")

    def cb_delete_point(self, msg: String):
        name = msg.data.strip()
        if not name or not self.data.node_exists(name):
            self.get_logger().warn(f"⚠️ 不存在: {name}")
            return
        degree = self.data.get_node_degree(name)
        self.data.remove_node(name)
        self.get_logger().info(f"🗑️ 删除: {name} (移除 {degree} 条边)")

    def cb_add_edge(self, msg: String):
        parts = msg.data.strip().split(',')
        if len(parts) < 2:
            self.get_logger().error("❌ 格式: 'a,b' 或 'a,b,w'")
            return
        n1, n2 = parts[0].strip(), parts[1].strip()
        weight = float(parts[2].strip()) if len(parts) >= 3 else None

        if not self.data.node_exists(n1) or not self.data.node_exists(n2):
            self.get_logger().error(f"❌ 节点不存在")
            return

        if self.data.add_edge(n1, n2, weight):
            w = weight if weight is not None else self.data.get_edge_weight(n1, n2)
            self.get_logger().info(f"✅ 连边: {n1}--{n2} (w={w:.2f})")

    def cb_remove_edge(self, msg: String):
        parts = msg.data.strip().split(',')
        if len(parts) != 2:
            self.get_logger().error("❌ 格式: 'a,b'")
            return
        n1, n2 = parts[0].strip(), parts[1].strip()
        if not self.data.has_edge(n1, n2):
            self.get_logger().warn(f"⚠️ 无边: {n1}--{n2}")
            return
        self.data.remove_edge(n1, n2)
        self.get_logger().info(f"✅ 删边: {n1}--{n2}")


def main(args=None):
    rclpy.init(args=args)
    node = TopologyGraphNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()