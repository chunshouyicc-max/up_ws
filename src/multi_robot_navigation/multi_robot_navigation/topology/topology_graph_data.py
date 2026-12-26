#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""拓扑图纯数据管理类 - 定时检查时间戳，变化时从磁盘读取JSON同步"""

import math
import os
import json
import tempfile
import shutil
import time
from typing import Dict, List, Optional, Tuple
from threading import Thread, Event

import networkx as nx


def _resolve_default_json_path() -> str:

    d = os.path.dirname(os.path.realpath(__file__))
    while d != os.path.dirname(d):
        d = os.path.dirname(d)
        if os.path.isfile(os.path.join(d, "package.xml")):
            return os.path.join(d, "json", "topology_map.json")
    raise RuntimeError("拓扑图路径解析失败")


class TopologyGraphData:
    DEFAULT_JSON_PATH = _resolve_default_json_path()
    def __init__(self, file_path: Optional[str] = None, read_only: bool = False, sync_interval: float = 0.5):
        self.graph = nx.Graph()
        self.file_path = file_path or self.DEFAULT_JSON_PATH
        self.read_only = read_only
        self.sync_interval = sync_interval

        self._stop_sync = Event()
        self._sync_thread: Optional[Thread] = None
        self._last_mtime: float = 0.0
        self._last_exists: bool = False

        os.makedirs(os.path.dirname(self.file_path), exist_ok=True)

        self._load_from_file()
        self._last_exists = os.path.exists(self.file_path)
        self._last_mtime = os.path.getmtime(self.file_path) if self._last_exists else 0.0

        if not read_only:
            self._start_sync()

    # ==================== 定时同步 ====================

    def _start_sync(self):
        if self._sync_thread is not None:
            return
        self._stop_sync.clear()
        self._sync_thread = Thread(target=self._sync_loop, daemon=True)
        self._sync_thread.start()

    def _stop_sync_thread(self):
        self._stop_sync.set()
        if self._sync_thread is not None:
            self._sync_thread.join(timeout=1.0)
            self._sync_thread = None

    def _sync_loop(self):
        while not self._stop_sync.is_set():
            time.sleep(self.sync_interval)
            if self._stop_sync.is_set():
                break

            current_exists = os.path.exists(self.file_path)
            current_mtime = os.path.getmtime(self.file_path) if current_exists else 0.0

            if current_exists != self._last_exists or current_mtime != self._last_mtime:
                self._last_exists = current_exists
                self._last_mtime = current_mtime
                self._load_from_file()

    # ==================== 节点 ====================

    def add_node(self, name: str, pose) -> bool:
        if self.read_only or name in self.graph:
            return False
        self.graph.add_node(
            name,
            position={'x': pose.position.x, 'y': pose.position.y, 'z': pose.position.z},
            orientation={'x': pose.orientation.x, 'y': pose.orientation.y,
                         'z': pose.orientation.z, 'w': pose.orientation.w}
        )
        self._save_to_file()
        return True

    def remove_node(self, name: str) -> bool:
        if self.read_only or name not in self.graph:
            return False
        self.graph.remove_node(name)
        self._save_to_file()
        return True

    def node_exists(self, name: str) -> bool:
        return name in self.graph

    def get_node_count(self) -> int:
        return len(self.graph.nodes)

    def get_node_degree(self, name: str) -> int:
        return self.graph.degree(name) if name in self.graph else 0

    def get_all_nodes(self) -> List[str]:
        return list(self.graph.nodes())

    def get_all_edges(self) -> List[Tuple[str, str, float]]:
        return [(u, v, data.get('weight', 1.0))
                for u, v, data in self.graph.edges(data=True)]

    def get_node_neighbors(self, name: str) -> List[str]:
        return list(self.graph.neighbors(name)) if name in self.graph else []

    def get_node_pose(self, name: str) -> Optional[Dict]:
        return self.graph.nodes[name] if name in self.graph else None

    # ==================== 边 ====================

    def add_edge(self, node1: str, node2: str, weight: Optional[float] = None) -> bool:
        if self.read_only or node1 not in self.graph or node2 not in self.graph:
            return False
        if node1 == node2:
            return False

        if self.graph.has_edge(node1, node2):
            self.graph.remove_edge(node1, node2)

        if weight is None:
            pos1 = self.graph.nodes[node1]['position']
            pos2 = self.graph.nodes[node2]['position']
            weight = math.sqrt(
                (pos1['x'] - pos2['x']) ** 2 +
                (pos1['y'] - pos2['y']) ** 2 +
                (pos1['z'] - pos2['z']) ** 2
            )

        self.graph.add_edge(node1, node2, weight=weight, cost=weight)
        self._save_to_file()
        return True

    def remove_edge(self, node1: str, node2: str) -> bool:
        if self.read_only or not self.graph.has_edge(node1, node2):
            return False
        self.graph.remove_edge(node1, node2)
        self._save_to_file()
        return True

    def has_edge(self, node1: str, node2: str) -> bool:
        return self.graph.has_edge(node1, node2)

    def get_edge_weight(self, node1: str, node2: str) -> Optional[float]:
        if not self.graph.has_edge(node1, node2):
            return None
        return self.graph[node1][node2].get('weight', 1.0)

    # ==================== 持久化 ====================

    def _save_to_file(self) -> bool:
        if self.read_only:
            return False
        try:
            data = {
                'nodes': {node: dict(attrs) for node, attrs in self.graph.nodes(data=True)},
                'edges': [{'from': u, 'to': v,
                           'cost': data.get('cost', data.get('weight', 1.0))}
                          for u, v, data in self.graph.edges(data=True)]
            }
            with tempfile.NamedTemporaryFile(
                    mode='w', delete=False, suffix='.json',
                    dir=os.path.dirname(self.file_path)
            ) as tmp:
                json.dump(data, tmp, indent=2)
                tmp_path = tmp.name
            shutil.move(tmp_path, self.file_path)
            self._last_exists = True
            self._last_mtime = os.path.getmtime(self.file_path)
            return True
        except Exception:
            return False

    def _load_from_file(self) -> bool:
        try:
            if not os.path.exists(self.file_path) or os.path.getsize(self.file_path) == 0:
                self.graph.clear()
                return True

            with open(self.file_path, 'r') as f:
                data = json.load(f)

            self.graph.clear()
            for node, attrs in data.get('nodes', {}).items():
                self.graph.add_node(node, **attrs)
            for edge in data.get('edges', []):
                self.graph.add_edge(
                    edge['from'], edge['to'],
                    weight=edge.get('cost', 1.0),
                    cost=edge.get('cost', 1.0)
                )
            return True
        except Exception:
            self.graph.clear()
            return True

    def __del__(self):
        self._stop_sync_thread()