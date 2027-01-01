#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")"
source ./env.sh
source ./settings.sh
if [[ -f settings.local.sh ]]; then source ./settings.local.sh; fi
case "$SITE" in school|test|match) ;; *) echo '无效场地'; exit 2;; esac
export BR_PAYLOAD="$PAYLOAD" BR_SITE="$SITE" BR_TEAM="$TEAM" BR_START="$START" BR_MAX_ERROR="$MAX_ERROR"
unset BR_NAV_UART BR_RECORD_MAP BR_ROUTE_GOAL BR_FILTER_REPLAY
export BR_COLOR_CALIB
action=${1:-}
if [[ -z "$action" ]];then
    echo "场地 $SITE  队伍 $TEAM  启动区 $START  模式 $MODE  载荷 $PAYLOAD  MID-360 $SENSOR  D435 $CAMERA"
    echo '1 建图  2 导航预览  3 固定停车打点  4 保存地图  5 查看定位  6 选目标或取消  7 仅定位  8 USART2 模拟自测  9 麦轮离线联调  10 旁听速度预览  11 控制器前后对比  12 实测边界  13 绕行联调  14 点云耗时  15 重试演练  16 重试自测  17 上场前检查  18 对抗决策仿真  19 双车动态对抗'
    echo '20 串口零帧  21 串口导航源  22 串口驱动  23 校验权重  24 编译视觉  25 视觉自测  26 YOLO 显示  27 YOLO ROS  28 RGB-D 回放  29 标定采集  30 求解外参  31 底盘系回放  32 方块实测  33 实时打点监看  34 场地标定与拓扑'
    echo '35 建图并录包  36 单独录包  37 生成分层路线  38 核验候选边  39 跨层导航预览  40 跨层仿真'
    echo '41 W5500 机构自测  42 机构观测  43 UDP本机桥  44 自身过滤回放建图  0 退出'
    read -rp '选择 > ' action
fi
case "$action" in
  41|mechanism-test)
    export ROS_DOMAIN_ID=199 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST OPENBLAS_NUM_THREADS=1
    python3 -m pytest -q tests/unit/test_mechanism.py
    python3 tests/integration/udp_bridge.py
    exec python3 tests/integration/w5500_bench.py ;;
  42|mechanism-shadow)
    export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST BR_REPLAY_CLOCK
    exec python3 -m br_bringup.mechanism_node ;;
  43|udp-bench)
    export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST BR_UDP_LOCAL BR_UDP_BOARD BR_MCU_EPOCH
    exec python3 -m br_bringup.w5500 ;;
  44|filtered-replay)
    export BR_FILTER_REPLAY=1 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
    SENSOR=false; CAMERA=false; mode=mapping ;;
  35|map-bag) export BR_RECORD_MAP=1; mode=mapping ;;
  36|bag) exec python3 -m br_bringup.recording ;;
  37|routes) if [[ $# -gt 0 ]]; then shift; fi
    exec python3 -m br_bringup.compile_field compile "$@" ;;
  38|approve-routes) exec python3 -m br_bringup.compile_field approve ;;
  39|route-nav)
    goal="${2:-}"
    if [[ -z "$goal" ]]; then read -rp '目标编号 1～13 > ' goal; fi
    [[ "$goal" =~ ^([1-9]|1[0-3])$ && "$PAYLOAD" == empty ]] || { echo '仅支持空载、有效编号'; exit 2; }
    export BR_ROUTE_GOAL="$goal"
    mode=auto ;;
  40|route-sim)
    mkdir -p log
    sim=$(mktemp -d "$UP_WS/log/field-sim-XXXXXX")
    OPENBLAS_NUM_THREADS=1 python3 tests/integration/field_run.py "$sim"
    python3 tests/integration/route_figure.py "$sim"/maps/school/routes-* "$sim/trajectory.png"
    echo "仿真图 $sim/trajectory.png"; exit 0 ;;
  1|map) mode=mapping ;;
  2|nav) mode="$MODE" ;;
  3|points) exec python3 -m br_bringup.menu ;;
  34|field-menu) exec python3 -m br_bringup.menu field ;;
  33|point-status) exec python3 -m br_bringup.menu monitor ;;
  4|save) exec ./save_map.sh "$SITE" ;;
  5|status) exec ros2 topic echo /br/position_source --qos-durability transient_local ;;
  6|goal) exec python3 -m br_bringup.menu goal ;;
  7|loc) mode=localization ;;
  20|serial-check|22|serial-drive)
    export BR_SERIAL_PORT="${BR_SERIAL_PORT:-}" BR_SERIAL_MODE=check
    if [[ "$action" == 22 || "$action" == serial-drive ]]; then
      export BR_SERIAL_MODE=drive
    fi
    exec python3 -m br_bringup.uart ;;
  21|serial-nav)
    [[ "$SENSOR" == true ]] || { echo '串口导航需现场传感器'; exit 2; }
    export BR_NAV_UART=1
    mode="$MODE" ;;
  8|link) exec python3 -m br_bringup.wire ;;
  9|drive-test|10|drive-preview)
    check="${BR_FIRMWARE:-$HOME/br_ws/BR-main}/Test/Mecanum/check.sh"
    if [[ ! -x "$check" ]]; then echo "未找到本机下位机联调入口 $check，请检查 BR_FIRMWARE"; exit 2; fi
    if [[ "$action" == 9 || "$action" == drive-test ]]; then exec "$check"; fi
    exec "$check" observe ;;
  11|compare) exec python3 tests/benchmarks/compare_motion.py ;;
  12|area) exec python3 -m br_bringup.areas ;;
  13|bypass-test)
    export OPENBLAS_NUM_THREADS=1 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
    ROS_DOMAIN_ID=174 python3 tests/integration/ros_bypass.py
    export ROS_DOMAIN_ID=176
    exec python3 tests/integration/ros_obstruction.py ;;
  14|cloud-bench) export OPENBLAS_NUM_THREADS=1; exec python3 tests/benchmarks/bench_cloud.py ;;
  15|retry)
    if [[ $# -gt 0 ]]; then shift; fi
    export OPENBLAS_NUM_THREADS=1 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
    exec python3 -m br_bringup.retry --mode "$MODE" --team "$TEAM" --start "$START" \
        --site "$SITE" --payload "$PAYLOAD" --timeout "$ICP_TIMEOUT" --max-error "$MAX_ERROR" "$@" ;;
  16|retry-test) export OPENBLAS_NUM_THREADS=1 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ROS_DOMAIN_ID=177
    exec python3 tests/integration/ros_retry.py ;;
  17|preflight) exec python3 -m br_bringup.readiness ;;
  18|match-test)
    if [[ $# -gt 0 ]]; then shift; fi
    exec python3 tests/strategy/simulate.py "$@" ;;
  19|duel)
    if [[ $# -gt 0 ]]; then shift; fi
    out="log/duel/run-$(date +%Y%m%d-%H%M%S)-$$"
    python3 tests/strategy/tournament.py --out "$out" "$@"
    # An explicit --out is handled by the CLI; the default directory is unique.
    if [[ -d "$out" ]]; then python3 tests/strategy/duel_report.py "$out"; echo "对局结果 $UP_WS/$out"; fi
    exit 0 ;;
  duel-view)
    if [[ $# -gt 0 ]]; then shift; fi
    exec python3 tests/strategy/duel_report.py "$@" ;;
  23|vision-model|vision-import) exec bash vision/vision.sh import "${2:-}" ;;
  24|vision-build) exec bash vision/vision.sh build ;;
  25|vision-test) exec bash vision/vision.sh test "${2:-}" ;;
  26|vision|27|vision-ros)
    [[ "$CAMERA" == false ]] || { echo '先停用导航相机并设 CAMERA=false'; exit 2; }
    if [[ "$action" == 26 || "$action" == vision ]]; then exec bash vision/vision.sh view; fi
    exec bash vision/vision.sh ros ;;
  29|calib-capture)
    [[ "$CAMERA" == false ]] || { echo '先停用导航相机并设 CAMERA=false'; exit 2; }
    exec python3 vision/calibrate.py capture ;;
  30|calib-solve)
    folder="${2:-}"
    if [[ -z "$folder" ]]; then read -rp '标定批次目录 > ' folder; fi
    exec python3 vision/calibrate.py solve "$folder" ;;
  32|calib-check) exec python3 vision/validate_cube.py ;;
  31|vision-base)
    folder="${2:-}"
    if [[ -z "$folder" ]]; then read -rp 'RGB-D 目录 > ' folder; fi
    bash vision/vision.sh replay "$folder" | python3 vision/extrinsic.py ;;
  28|vision-replay)
    input="${2:-}"
    if [[ -z "$input" ]]; then read -rp 'RGB-D 目录 > ' input; fi
    exec bash vision/vision.sh replay "$input" ;;
  0) exit 0 ;;
  *) echo '请运行 ./run.sh 查看菜单';exit 2 ;;
esac
exec ros2 launch br_bringup br.launch.py "mode:=$mode" "site:=$SITE" "team:=$TEAM" \
    "start:=$START" "sensor:=$SENSOR" "camera:=$CAMERA" "payload:=$PAYLOAD" "timeout:=$ICP_TIMEOUT"
