#!/bin/bash
set -e
cd "$(dirname "$0")"
source ./env.sh
export MAKEFLAGS=-j1 CMAKE_BUILD_PARALLEL_LEVEL=1
colcon build --symlink-install --parallel-workers 2 "$@" --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3
