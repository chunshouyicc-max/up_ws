#!/bin/bash
set -e
cd "$(dirname "$0")"
source ./env.sh
export ROS_DOMAIN_ID=163 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
python3 -m pytest -q tests/test_local.py tests/test_motion.py tests/test_drive_link.py tests/test_omni.py tests/test_field.py tests/test_workflow.py src/multi_robot_navigation/test/test_preempt.py
python3 -m br_bringup.wire
python3 -m pytest -q tests/test_uart.py
ROS_DOMAIN_ID=191 python3 tests/uart_ros.py
ROS_DOMAIN_ID=170 python3 tests/ros_motion.py
./run.sh bypass-test
ROS_DOMAIN_ID=162 python3 tests/mapping.py
ROS_DOMAIN_ID=171 python3 tests/loop_points.py
domain=163
for scenario in good missing mismatch bad timeout slam; do
    domain=$((domain+1))
    ROS_DOMAIN_ID=$domain BR_TEST_CASE=$scenario python3 tests/smoke.py
done
ROS_DOMAIN_ID=175 BR_TEST_CASE=arena python3 tests/smoke.py
