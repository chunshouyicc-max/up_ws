"""Directed mission search, planar OmniLOS and guarded uphill motion."""

import math
import networkx as nx
import numpy as np
from multi_robot_navigation.core.omni import OmniLOS, wrap
from multi_robot_navigation.core.sweep import blocked, inside_body
from .terrain import require, cell, SIZE

LIMITS = dict(
    ax=0.55,
    ayaw=1.0,
    vx_max=0.45,
    wz_max=0.65,
    jerk=6.0,
    yaw_jerk=12.0,
    corner_radius=0.05,
    omni_look_min=0.12,
    omni_look_max=0.36,
    look_time=0.5,
    cross_gain=0.5,
    feedback_gain=0.0,
    k_steer=1.0,
    k_yaw=1.6,
    beta_cap_deg=45.0,
)


def plan(data, source, goal):
    graph = nx.DiGraph()
    for edge in data["edges"]:
        a, b = edge["src"], edge["dst"]
        if edge["kind"] == "flat":
            require(data["nodes"][a]["level"] == data["nodes"][b]["level"], "普通边不能跨层")
            graph.add_edge(
                b, a, cost=edge["seconds"], part=dict(edge, src=b, dst=a, path=edge["path"][::-1])
            )
        else:
            require(edge["kind"] == "up" and (a, b) == ("2", "3"), "未知跨层通道")
        graph.add_edge(a, b, cost=edge["seconds"], part=edge)
    if "13" not in (source, goal) and "13" in graph:
        graph.remove_node("13")
    try:
        keys = nx.shortest_path(graph, source, goal, weight="cost")
    except (nx.NetworkXNoPath, nx.NodeNotFound) as exc:
        raise ValueError("无已核验通路") from exc
    return [graph[a][b]["part"] for a, b in zip(keys, keys[1:])]


class Follower:
    def __init__(self, data, free, parts):
        self.data, self.free, self.parts = data, free, list(parts)
        self.prev = (0.0, 0.0, 0.0)
        self.los = None
        self.ramp_index = 0
        self.exit_stamps = set()
        self.started = None

    def step(self, p, stamp, obstacle_xy, pitch, roll):
        if not self.parts:
            return (0.0, 0.0, 0.0)
        require(np.isfinite([*p, stamp, pitch, roll]).all() and abs(roll) < 0.18, "姿态异常")
        edge = self.parts[0]
        if self.started is None:
            self.started = stamp
        require(0 <= stamp - self.started < edge["seconds"] * 4 + 20, "路段超时")
        if edge["kind"] == "up":
            cmd, done = self.uphill(p, pitch, edge, stamp)
        else:
            name = self.data["nodes"][edge["src"]]["level"]
            grid = self.free[name]
            require(
                abs(p[2] - edge["path"][-1][2]) <= 0.10 and abs(pitch) < 0.16, "平地高度或俯仰异常"
            )
            if self.los is None:
                self.los = OmniLOS(p, edge["path"][-1], [], LIMITS, 0.05, 5, via=edge["path"][1:-1])
            cmd, done = self.los.step(p, self.prev, stamp)
            c, s = math.cos(p[3]), math.sin(p[3])
            velocity = np.array([c * cmd[0] - s * cmd[1], s * cmd[0] + c * cmd[1]])
            ij = cell(p[:2] + np.linspace(0, 0.55, 15)[:, None] * velocity)
            require(np.all((ij >= 0) & (ij < SIZE)) and grid[tuple(ij.T)].all(), "驶出已确认支撑面")
        require(not inside_body(obstacle_xy) and not blocked(obstacle_xy, *cmd), "障碍侵入扫掠区")
        if done:
            self.parts.pop(0)
            self.los = self.started = None
            self.ramp_index = 0
            cmd = (0.0, 0.0, 0.0)
        self.prev = cmd
        return cmd

    def uphill(self, p, pitch, edge, stamp):
        path = np.asarray(edge["path"])
        i = self.ramp_index
        i += int(np.argmin(np.linalg.norm(path[i : i + 6, :2] - p[:2], axis=1)))
        self.ramp_index = i
        ref = path[i]
        angle = wrap(ref[3] - p[3])
        offset = ref[:2] - p[:2]
        cross = -math.sin(ref[3]) * offset[0] + math.cos(ref[3]) * offset[1]
        require(
            abs(angle) < 0.16
            and abs(cross) < 0.045
            and np.linalg.norm(offset) < 0.09
            and abs(p[2] - ref[2]) < 0.08
            and abs(pitch) < 0.5,
            "偏离坡道示教或姿态超限",
        )
        goal = np.asarray(self.data["nodes"]["3"]["pose"])
        remaining = np.linalg.norm(goal[:2] - p[:2])
        if remaining < 0.015:
            require(abs(pitch) < 0.09 and abs(p[2] - goal[2]) < 0.05, "坡顶未平稳")
            require(abs(wrap(goal[3] - p[3])) < 0.18, "坡顶方向不符")
            self.exit_stamps.add(stamp)
            return (0.0, 0.0, 0.0), len(self.exit_stamps) >= 5
        self.exit_stamps.clear()
        target = path[min(i + 3, len(path) - 1)]
        turn = wrap(target[3] - p[3])
        vx = min(0.18, self.prev[0] + 0.015, 0.9 * remaining)
        return (vx, 0.0, float(np.clip(1.6 * turn + 2.5 * cross, -0.25, 0.25))), False
