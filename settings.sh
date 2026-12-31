BR_SERIAL_PORT=""   # 在 settings.local.sh 指定 /dev/serial/by-id/...
# 公共默认值。个人覆盖写入 settings.local.sh，不随版本上传。
SITE=school         # school / test / match
TEAM=red            # red / blue
START=ground1       # ground1 / ground2 / l1
MODE=auto           # auto / slam / localization
SENSOR=true         # 回放外部点云时设为 false
CAMERA=false        # D435 仅采集
ICP_TIMEOUT=5.0     # s
MAX_ERROR=0.03      # m，场地标定拟合和独立检查各自最大残差
PAYLOAD=empty       # empty / earth 后双大地 / sky 前单天空，预览限速
BR_COLOR_CALIB=""   # 实测验收后在 settings.local.sh 指向 calibration/<批次>/result.json
