#!/bin/bash
set -e
cd "$(dirname "$0")"
source ./env.sh
export ROS_DOMAIN_ID=163 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
python3 -m pytest -q tests/unit tests/strategy src/multi_robot_navigation/test/test_preempt.py
python3 -m br_bringup.wire
python3 -m pytest -q tests/test_uart.py
ROS_DOMAIN_ID=191 python3 tests/uart_ros.py
ROS_DOMAIN_ID=170 python3 tests/integration/ros_motion.py
./run.sh bypass-test
ROS_DOMAIN_ID=162 python3 tests/localization/mapping.py
ROS_DOMAIN_ID=171 python3 tests/localization/loop_points.py
ROS_DOMAIN_ID=172 python3 tests/localization/loop_guard.py
ROS_DOMAIN_ID=173 python3 tests/localization/seed_window.py
domain=163
for scenario in good missing mismatch bad timeout slam; do
    domain=$((domain+1))
    ROS_DOMAIN_ID=$domain BR_TEST_CASE=$scenario python3 tests/integration/smoke.py
done
ROS_DOMAIN_ID=175 BR_TEST_CASE=arena python3 tests/integration/smoke.py

./run.sh retry-test

if [[ "${1:-}" == --all ]]; then
    ROS_DOMAIN_ID=196 OPENBLAS_NUM_THREADS=1 python3 tests/integration/filtered_lio.py
    ROS_DOMAIN_ID=198 OPENBLAS_NUM_THREADS=1 python3 tests/integration/udp_bridge.py
    ROS_DOMAIN_ID=199 OPENBLAS_NUM_THREADS=1 python3 tests/integration/w5500_bench.py
    OPENBLAS_NUM_THREADS=1 python3 tests/integration/half_field.py
    OPENBLAS_NUM_THREADS=1 python3 tests/integration/field_run.py
    ROS_DOMAIN_ID=188 OPENBLAS_NUM_THREADS=1 python3 tests/integration/route_ros.py
    ./run.sh vision-model
    ./run.sh vision-build
    ./run.sh vision-test
fi
