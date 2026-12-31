#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/.."
source ./env.sh
root="$PWD/vision/game_1"
bin="$PWD/build/vision/game_1_pose"
name=yolo11n_seg_train2_last.onnx
model="$root/models/$name"
expected=900adc83782c71a6659d27534d26bd35bad70741ae2620538cc29defb4a48fe8
check_model() {
    [[ -f "$1" ]] || { echo "缺少 $1，请执行 ./run.sh vision-import" >&2; exit 2; }
    [[ "$(sha256sum "$1" | cut -d' ' -f1)" == "$expected" ]] || { echo 'YOLO 权重 SHA256 不符，停止' >&2; exit 2; }
}
case "$1" in
    import)
        if [[ -f "$model" ]]; then check_model "$model"; echo "PASS $name SHA256"; exit; fi
        file="${2:-$HOME/yolorf_ws/game_1/models/$name}"
        check_model "$file"
        mkdir -p "$root/models"
        if [[ ! -e "$model" ]]; then cp -n "$file" "$model"; fi
        check_model "$model"
        echo "PASS $name SHA256"
        exit ;;
    build)
        cmake -S "$root" -B build/vision -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON
        cmake --build build/vision -j2
        exit ;;
    test)
        export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ROS_DOMAIN_ID=192
        ctest --test-dir build/vision --no-tests=error --output-on-failure
        check_model "$model"
        python3 -m pytest -q vision/test_calibration.py
        exec python3 vision/check.py "$bin" "$root" "${2:-}" ;;
esac
check_model "$model"
[[ -x "$bin" ]] || { echo '先执行 ./run.sh vision-build'; exit 2; }
case "$1" in
    view) exec "$bin" --root "$root" --yolo ;;
    ros) exec python3 vision/publish.py "$bin" "$root" ;;
    replay)
        [[ -d "${2:-}" ]] || { echo '请指定 RGB-D 目录'; exit 2; }
        exec "$bin" --root "$root" --yolo --source rgbd --input "$2" --headless ;;
    *) exit 2 ;;
esac
