"""Run in a private ROS domain with the velocity output remapped."""
import time
from unittest.mock import patch

import networkx as nx
import pytest
import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from rclpy.executors import SingleThreadedExecutor
from std_msgs.msg import String

from multi_robot_navigation.controllers.nav_controller import NavController
from multi_robot_navigation.scripts.nav_scheduler import NavScheduler


class Graph:
    def __init__(self):
        self.graph = nx.path_graph("ABCD")

    def node_exists(self, name):
        return name in self.graph

    def get_all_nodes(self):
        return self.graph.nodes

    def get_node_neighbors(self, name):
        return list(self.graph.neighbors(name))

    def get_node_pose(self, name):
        return dict(position=dict(x="ABCD".index(name)*4, y=0, z=0),
                    orientation=dict(x=0, y=0, z=0, w=1))


@pytest.fixture
def pair():
    args = ['--ros-args', '-r', '__ns:=/test_nav']
    for name in ('nav_goal_name', 'nav_complete', 'nav_stopped', 'navigation_complete',
                 'nav_path', 'global_plan', 'nav_cancel', 'nav_pause', 'nav_resume',
                 'obstacle_state', 'cmd_vel', 'tf', 'tf_static'):
        args.extend(['-r', f'/{name}:=/test_nav/{name}'])
    rclpy.init(args=args)
    ex = SingleThreadedExecutor()
    s = NavScheduler(Graph())
    c = NavController()
    ex.add_node(s)
    ex.add_node(c)
    pose = PoseStamped()
    pose.header.frame_id = 'map'
    pose.pose.orientation.w = 1.
    done, speeds = [], []
    s.create_subscription(String, '/navigation_complete', lambda m: done.append(m.data), 10)
    s.create_subscription(Twist, '/cmd_vel', speeds.append, 10)
    goal = c.create_publisher(String, '/nav_goal_name', 10)

    def wait(condition):
        deadline = time.monotonic()+3
        while not condition():
            assert time.monotonic() < deadline, 'ROS event timeout'
            ex.spin_once(timeout_sec=0.02)

    try:
        with patch('multi_robot_navigation.scripts.nav_scheduler.get_current_pose',
                   return_value=pose) as tf:
            wait(lambda: goal.get_subscription_count() and
                 s.nav_path_pub.get_subscription_count() and
                 c.complete_pub.get_subscription_count())
            goal.publish(String(data='D'))
            wait(lambda: c.is_active and c.target_x == 4)
            yield s, c, tf, done, speeds, goal, wait
    finally:
        ex.shutdown()
        c.destroy_node()
        s.destroy_node()
        rclpy.shutdown()


def test_switch(pair):
    s, c, tf, done, speeds, goal, wait = pair
    tf.return_value.pose.position.x = 1.5
    goal.publish(String(data='A'))
    wait(lambda: c.is_active and c.target_x == 0)
    assert s.path_segments[0].poses[0].pose.position.x == 1.5
    assert not done


@pytest.mark.parametrize('failure', ['invalid', 'no_pose'])
def test_failure(pair, failure):
    s, c, tf, done, speeds, goal, wait = pair
    if failure == 'no_pose':
        tf.return_value = None
    goal.publish(String(data='X' if failure == 'invalid' else 'B'))
    wait(lambda: tf.call_count==2 and not c.is_active and speeds)
    assert not s.is_navigating and not s.path_segments and not done
    assert speeds[-1] == Twist()


def test_latest_goal_and_late_completions(pair):
    s, c, tf, done, speeds, goal, wait = pair
    old = c._segment_id
    c.pause_cb(String())
    s.cb_nav_goal_name(String(data='C'))
    first_stop = s._stop_id
    s.cb_nav_goal_name(String(data='B'))
    s.cb_stopped(String(data=first_stop))
    assert tf.call_count == 1
    tf.return_value.pose.position.x = 2.
    wait(lambda: c.is_active and c._segment_id != old)
    assert c.target_x == 4 and s.task_name == 'B' and not c.is_paused
    assert tf.call_count == 2
    first = c._segment_id
    for token in [old, '', first_stop]:
        s.cb_nav_complete(String(data=token))
    assert s.current_index == 0 and not done
    c._finish('test arrival')
    wait(lambda: c.is_active and c._segment_id != first)
    assert s.current_index == 1 and not c._rotate_then_los
    for token in [first, old]:
        s.cb_nav_complete(String(data=token))
    assert s.is_navigating and s.current_index == 1
    c._finish('test alignment')
    wait(lambda: done)
    assert done == ['B'] and not s.is_navigating


def test_completed_before_stop_request(pair):
    s, c, tf, done, speeds, goal, wait = pair
    c._finish('old task in flight')
    s.cb_nav_goal_name(String(data='C'))
    wait(lambda: s.task_name == 'C' and c.is_active)
    assert s.current_index == 0 and not done
    assert c._segment_id == s._expected


def test_near_target_keeps_final_orientation(pair):
    s, c, tf, done, speeds, goal, wait = pair
    tf.return_value.pose.position.x = 3.8
    goal.publish(String(data='B'))
    wait(lambda: s.task_name == 'B' and c.is_active)
    assert [len(seg.poses) for seg in s.path_segments] == [2, 1]
    assert s.path_segments[0].poses[0].pose.position.x == 3.8


def test_control_loop_reaches_new_destination(pair):
    s, c, tf, done, speeds, goal, wait = pair
    tf.return_value.pose.position.x = 2.
    with patch.object(c, '_get_pose', return_value=(2., 0., 0., 0.)) as pose:
        goal.publish(String(data='B'))
        wait(lambda: s.task_name == 'B' and c.is_active)
        wait(lambda: any(cmd.linear.x > 0 for cmd in speeds))
        pose.return_value = (4., 0., 0., 0.)
        wait(lambda: done)
        assert done == ['B'] and not c.is_active
