#!/usr/bin/env python3
# -*- coding: utf-8 -*-

from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    """生成 LaunchDescription: 4 个节点各自独立进程。"""
    return LaunchDescription([
        Node(
            package='multi_robot_navigation',
            executable='topology_graph',
            name='topology_graph',
            output='screen',
        ),
        Node(
            package='multi_robot_navigation',
            executable='nav_scheduler',
            name='nav_scheduler',
            output='screen',
        ),
        Node(
            package='multi_robot_navigation',
            executable='nav_controller',
            name='nav_controller',
            output='screen',
        ),
        Node(
            package='multi_robot_navigation',
            executable='lidar_2d',
            name='lidar_2d',
            output='screen',
        ),
    ])