#!/usr/bin/env bash
# Workspace-local dependencies on a Jazzy host with Livox SDK2 already installed.
set -eo pipefail
cd "$(dirname "$0")"
test -r /opt/ros/jazzy/setup.bash || { echo "需要 ROS 2 Jazzy"; exit 1; }
test -r /usr/local/lib/liblivox_lidar_sdk_shared.so || { echo "请先安装 Livox SDK2"; exit 1; }
mkdir -p maps/{school,test,match} .deps
touch .deps/COLCON_IGNORE
cd .deps
if [[ ! -f prefix/share/sophus/cmake/SophusConfig.cmake ]]; then
    if [[ ! -d sophus ]];then
        git clone --depth 1 --branch 1.22.10 https://github.com/strasdat/Sophus.git sophus
    fi
    [[ $(git -C sophus rev-parse HEAD) == de0f8d3d92bf776271e16de56d1803940ebccab9 ]] || exit 1
    cmake -S sophus -B build -DCMAKE_INSTALL_PREFIX="$PWD/prefix" -DCMAKE_EXPORT_PACKAGE_REGISTRY=OFF \
        -DCMAKE_EXPORT_NO_PACKAGE_REGISTRY=ON -DSOPHUS_USE_BASIC_LOGGING=ON -DBUILD_SOPHUS_TESTS=OFF -DBUILD_SOPHUS_EXAMPLES=OFF
    cmake --install build --prefix "$PWD/prefix"
fi
if [[ ! -f gtsam/opt/ros/jazzy/lib/cmake/GTSAM/GTSAMConfig.cmake ]];then
    dst=$(mktemp -d "$PWD/gtsam-XXXXXXXX")
    (cd "$dst" && apt-get download ros-jazzy-gtsam)
    dpkg-deb -x "$dst"/ros-jazzy-gtsam_*.deb gtsam
fi
echo '工作空间依赖已就绪'
