#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import math
import rclpy.time
from typing import Optional, Tuple, List

import networkx as nx
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path

from multi_robot_navigation.topology.topology_graph_data import TopologyGraphData


def _norm_angle(a: float) -> float:
    """归一化到 (-pi, pi]。"""
    while a > math.pi:
        a -= 2.0 * math.pi
    while a <= -math.pi:
        a += 2.0 * math.pi
    return a


class TopologyPlanner:
    """拓扑图路径规划 - 纯计算类"""

    # P 离最近拓扑点 A 小于此值 -> 直接从 A 出发，不选入口点 X
    PROXIMITY_THRESHOLD = 0.5

    def __init__(self, graph: TopologyGraphData, frame="map"):
        self.graph = graph
        self.frame = frame
        self.excluded = set()
        self.reverse_entry = None
        self.unavailable = set()
        self.last_route = []

    # ================================================================
    # 规划（含入口边选择）
    # ================================================================
    def plan(self, goal: str, pose) -> Tuple[Optional[Path], Optional[List[str]]]:
        """规划路径（含入口边选择）。

        1. 找离 P 最近的拓扑点 A
        2. 判断 P 是否贴近 A：
             dist(P, A) < PROXIMITY_THRESHOLD -> 直接从 A 出发
             否则 -> 选入口点 X（A 的邻居中与 AP 夹角最小的）
        3. A* 从 A 到 goal
        4. 重排 final（仅非贴近 A 时）
        5. 末尾追加 goal（朝向对齐）
        """
        self.last_route = []
        if not self.graph.node_exists(goal):
            return None, None
        if pose is None:
            return None, None

        A = self._find_closest_node(pose.pose)
        if A is None:
            return None, None

        # ---- A* 从 A 到 goal ----
        g = self.graph.graph
        if self.frame == 'field':
            # Filter before search: a cheaper cross-floor shortcut must not hide a planar path.
            point = pose.pose.position
            def pos(n):
                return g0.nodes[n]['position']
            g0 = g
            g = nx.subgraph_view(g0,
                filter_node=lambda n: n not in self.unavailable and abs(pos(n)['z'] - point.z) <= .12,
                filter_edge=lambda a,b: (frozenset((a,b)) not in self.excluded and
                                         abs(pos(a)['z']-pos(b)['z']) <= .12))
            if goal not in g:
                return None, None
            # Enter only at a nearby node or from a segment the robot is on.
            nearby = math.hypot(point.x-pos(A)['x'],point.y-pos(A)['y'])
            if nearby > .12:
                if self.reverse_entry:
                    # A blockage reported midway along a commissioned bidirectional
                    # edge permits a retreat to its origin, never crossing the blockage.
                    u,v = self.reverse_entry
                    if not g0.has_edge(u,v) or u not in g:
                        return None,None
                    dx,dy = pos(v)['x']-pos(u)['x'],pos(v)['y']-pos(u)['y']
                    length = math.hypot(dx,dy)
                    if length < .01:
                        return None,None
                    px,py = point.x-pos(u)['x'],point.y-pos(u)['y']
                    if (not 0 <= px*dx+py*dy <= length**2 or
                            abs(px*dy-py*dx) > .12*length):
                        return None,None
                    try:
                        route = nx.shortest_path(g,u,goal,weight='weight')
                    except nx.NetworkXNoPath:
                        return None,None
                    self.last_route = [v]+route
                    return self.path_for_nodes([u]+route+[goal]),route+[goal]
                candidates = []
                for u,v in g.edges:
                    x,y = pos(u)['x'],pos(u)['y']
                    dx,dy = pos(v)['x']-x,pos(v)['y']-y
                    length = math.hypot(dx,dy)
                    if length < .01:
                        continue
                    along = ((point.x-x)*dx+(point.y-y)*dy)/length
                    side = abs((point.x-x)*dy-(point.y-y)*dx)/length
                    if 0 <= along <= length and side <= .12:
                        candidates.append((side,u,v,along/length))
                if not candidates:
                    return None,None
                _,u,v,f = min(candidates)
                options = []
                for entry,fraction in ((u,f),(v,1-f)):
                    try:
                        cost, route = nx.single_source_dijkstra(g,entry,goal,weight='weight')
                    except nx.NetworkXNoPath:
                        continue
                    options.append((cost+fraction*g[u][v]['weight'],route))
                if not options:
                    return None,None
                route = min(options)[1]
                # The scheduler replaces the first anchor with the live pose.
                self.last_route = [v if route[0] == u else u] + route
                return self.path_for_nodes([route[0]]+route+[goal]), route+[goal]
        if A == goal:
            p = [A]
        else:
            try:
                p = nx.astar_path(g, A, goal, weight='weight')
            except nx.NetworkXNoPath:
                return None, None

        if self.frame == 'field':
            # Only commission planar segments until the lift has an action protocol.
            if any(abs(self.graph.get_node_pose(n)['position']['z'] - pose.pose.position.z) > 0.12 for n in p):
                return None, None
            self.last_route = p if len(p)>1 else [A,A]
            if len(p) == 1:
                return self.path_for_nodes([A, A]), [A]
            return self.path_for_nodes(p + [goal]), p[1:] + [goal]

        # ---- 判断 P 是否贴近 A ----
        posA = self.graph.get_node_pose(A)['position']
        dist_pa = math.hypot(
            pose.pose.position.x - posA['x'],
            pose.pose.position.y - posA['y'],
        )

        if dist_pa < self.PROXIMITY_THRESHOLD:
            # P 贴近 A -> 直接从 A 出发
            final = p
        else:
            # P 远离 A -> 选入口点 X + 重排
            neighbors = self.graph.get_node_neighbors(A)
            if not neighbors:
                # 孤立点：直接去 A
                final = [A]
            else:
                if len(neighbors) == 1:
                    X = neighbors[0]
                else:
                    X = self._select_entry_neighbor(
                        A, neighbors, pose.pose)

                if len(p) == 1:
                    final = [X, A]
                elif len(p) >= 2 and p[1] == X:
                    final = p
                else:
                    final = [X] + p

        # ---- 末尾追加 goal：切出最后一个 1 点段，原地旋转到目标朝向 ----
        final = final + [goal]

        goal_names = final[1:]
        return self.path_for_nodes(final), goal_names

    # ================================================================
    # 内部
    # ================================================================
    def _find_closest_node(self, pose) -> Optional[str]:
        nodes = self.graph.get_all_nodes()
        if not nodes:
            return None

        closest, min_dist = None, float('inf')
        for name in nodes:
            if name in self.unavailable:
                continue
            data = self.graph.get_node_pose(name)
            if data is None:
                continue
            p = data['position']
            if self.frame == 'field' and abs(p['z'] - pose.position.z) > 0.12:
                continue
            dist = math.hypot(p['x'] - pose.position.x,
                              p['y'] - pose.position.y)
            if dist < min_dist:
                min_dist, closest = dist, name
        return closest

    def _select_entry_neighbor(self, A: str, neighbors: List[str], pose) -> str:
        """选与 AP 夹角最小的邻居。

        AP 方向 = P - A
        AX 方向 = X - A
        夹角   = |norm_angle(angle(AX) - angle(AP))|
        """
        posA = self.graph.get_node_pose(A)['position']
        ap_dx = pose.position.x - posA['x']
        ap_dy = pose.position.y - posA['y']
        ap_yaw = math.atan2(ap_dy, ap_dx)

        best_x, best_diff = neighbors[0], float('inf')
        for n in neighbors:
            posN = self.graph.get_node_pose(n)['position']
            ax_dx = posN['x'] - posA['x']
            ax_dy = posN['y'] - posA['y']
            ax_yaw = math.atan2(ax_dy, ax_dx)
            diff = abs(_norm_angle(ax_yaw - ap_yaw))
            if diff < best_diff:
                best_diff, best_x = diff, n
        return best_x

    def path_for_nodes(self, path: list) -> Path:
        msg = Path()
        msg.header.stamp = rclpy.time.Time().to_msg()
        msg.header.frame_id = self.frame

        for name in path:
            data = self.graph.get_node_pose(name)
            if data is None:
                continue
            p, o = data['position'], data['orientation']
            pose = PoseStamped()
            pose.header = msg.header
            pose.pose.position.x = float(p['x'])
            pose.pose.position.y = float(p['y'])
            pose.pose.position.z = float(p['z'])
            pose.pose.orientation.x = float(o['x'])
            pose.pose.orientation.y = float(o['y'])
            pose.pose.orientation.z = float(o['z'])
            pose.pose.orientation.w = float(o['w'])
            msg.poses.append(pose)

        return msg