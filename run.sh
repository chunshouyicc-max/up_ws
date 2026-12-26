#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")"
source ./env.sh
source ./settings.sh
if [[ -f settings.local.sh ]]; then source ./settings.local.sh; fi
case "$SITE" in school|test|match) ;; *) echo '无效场地'; exit 2;; esac
export BR_SITE="$SITE" BR_TEAM="$TEAM" BR_START="$START" BR_MAX_ERROR="$MAX_ERROR"
action=${1:-}
if [[ -z "$action" ]];then
    echo "场地 $SITE  队伍 $TEAM  启动区 $START  模式 $MODE  MID-360 $SENSOR  D435 $CAMERA"
    echo '1 建图  2 导航预览  3 打点与标定  4 保存地图  5 查看定位  6 选目标或取消  7 仅定位  8 TCP 本机自测  0 退出'
    read -rp '选择 > ' action
fi
case "$action" in
  1|map) mode=mapping ;;
  2|nav) mode="$MODE" ;;
  3|points) exec python3 -m br_bringup.menu ;;
  4|save) exec ./save_map.sh "$SITE" ;;
  5|status) exec ros2 topic echo /br/position_source --qos-durability transient_local ;;
  6|goal) exec python3 -m br_bringup.menu goal ;;
  7|loc) mode=localization ;;
  8|link) exec python3 -m br_bringup.wire ;;
  0) exit 0 ;;
  *) echo '请运行 ./run.sh 查看菜单';exit 2 ;;
esac
exec ros2 launch br_bringup br.launch.py "mode:=$mode" "site:=$SITE" "team:=$TEAM" \
    "start:=$START" "sensor:=$SENSOR" "camera:=$CAMERA" "timeout:=$ICP_TIMEOUT"
