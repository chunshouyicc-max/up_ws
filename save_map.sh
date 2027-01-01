#!/bin/bash
set -e
cd "$(dirname "$0")"
source ./env.sh
case "$1" in school|test|match) ;; *) echo "Usage: ./save_map.sh school|test|match"; exit 2;; esac
dest="$UP_WS/maps/$1"
mkdir -p "$dest"
if [[ -n "$(ls -A "$dest")" ]]; then echo "Refusing to overwrite $dest"; exit 1; fi
ros2 service call /pgo/save_maps interface/srv/SaveMaps "{file_path: '$dest', save_patches: true}"
test -s "$dest/map.pcd" && test -s "$dest/poses.txt" && test -s "$dest/waypoints.yaml" || exit 1
echo "$dest/map.pcd"

source ./settings.sh
if [[ -f settings.local.sh ]]; then source ./settings.local.sh; fi
export BR_TEAM="$TEAM" BR_MAX_ERROR="$MAX_ERROR"
if ! OPENBLAS_NUM_THREADS=1 python3 -m br_bringup.half_field "$dest"; then
    echo '地图已保存，field 未完成，请查看原因并使用 field-menu 标定' >&2
    exit 3
fi
