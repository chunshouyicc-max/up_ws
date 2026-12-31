# BR 测试索引

日常从工作空间根目录执行 `./verify.sh`。它加载 ROS 2 Jazzy 环境，用本机隔离域串行跑自动检查。测试不代表实车动作已验收。请勿把测试域接入实车执行端，也不要同时启动占用相同域的任务。

| 目录 | 内容 | 常用入口 |
|---|---|---|
| [strategy](strategy) | [12 个场景](strategy/scenarios.py)、[事件回放](strategy/simulate.py)、[决策断言](strategy/test_match.py) | `./run.sh match-test` 或 `./run.sh match-test M10` |
| [双车动态对抗](../docs/duel/README.md) | [多轮对局](strategy/tournament.py)、[独立核账](strategy/audit_duel.py)、[对抗回归](strategy/test_duel.py)、[强对手](strategy/challenge.py)、[分段耗时](strategy/pace_sweep.py) | `./run.sh duel` 或 `./run.sh duel --rival builder --seeds 10` |
| [unit](unit) | 7 个单测文件，涵盖通信、场地、暂停联锁、局部感知和规划、运动、全向控制、工作流程 | 下方 pytest 命令 |
| [localization](localization) | 4 个真实 ROS 节点的合成数据测试，覆盖建图、保存、回环修正、错误回环拒绝与初始化 | `./verify.sh` |
| [integration](integration) | 5 个联调脚本，覆盖运动、绕行、备用路径、导航启动和重试 | `./run.sh bypass-test`、`./run.sh retry-test` |
| [benchmarks](benchmarks) | 2 个单独运行的基准，控制器前后对比与合成点云耗时 | `./run.sh compare`、`./run.sh cloud-bench` |

串口验证还包括根目录下的 test_uart.py 和 uart_ros.py。可选 BR 源码联调见 [USART2](../docs/USART2.md)。运行 `./verify.sh --all` 加测 [game_1 视觉](../order.md#vision)，包括无设备 RGB-D 位姿、ONNX 推理和 ROS JSON 回读。

## 按问题查找

- 先检查地图和坐标。看 [test_field.py](unit/test_field.py)、[test_workflow.py](unit/test_workflow.py)、[mapping.py](localization/mapping.py)。
- 回环后打点变化或启动不稳定。看 [loop_points.py](localization/loop_points.py)、[loop_guard.py](localization/loop_guard.py)、[seed_window.py](localization/seed_window.py)。
- 路线被堵、退路、障碍物。看 [test_local.py](unit/test_local.py)、[ros_bypass.py](integration/ros_bypass.py)、[ros_obstruction.py](integration/ros_obstruction.py)。
- 运动与下位机接口。看 [test_omni.py](unit/test_omni.py)、[test_motion.py](unit/test_motion.py)、[ros_motion.py](integration/ros_motion.py)、[test_drive_link.py](unit/test_drive_link.py)。
- 导航启动或重试。看 [smoke.py](integration/smoke.py)、[test_interlock.py](unit/test_interlock.py)、[ros_retry.py](integration/ros_retry.py)。通用自测仍保留从地面格到另一地面格的合成搬运场景，未验证真实 L1 重启。比赛流程见 [BR 整场对抗策略](../docs/BR整场对抗策略.md)。
- 计算耗时。看 [bench_cloud.py](benchmarks/bench_cloud.py)、[compare_motion.py](benchmarks/compare_motion.py)。后者需要可读取历史基线，默认写入 log/motion-comparison.csv。保留旧结果时使用下面的独立输出名。

## 单独执行

```bash
cd ~/up_ws
source env.sh
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST OPENBLAS_NUM_THREADS=1
ROS_DOMAIN_ID=163 python3 -m pytest -q tests/unit tests/strategy src/multi_robot_navigation/test/test_preempt.py
ROS_DOMAIN_ID=172 python3 tests/localization/loop_guard.py
ROS_DOMAIN_ID=177 python3 tests/integration/ros_retry.py wide
python3 tests/benchmarks/compare_motion.py --output "log/motion-$(date +%Y%m%d_%H%M%S).csv"
```

[调度抢占测试](../src/multi_robot_navigation/test/test_preempt.py) 保持 ROS 包原生位置，已在 verify.sh 中单独收集。[导航包旧工具](../src/multi_robot_navigation/multi_robot_navigation/test) 含仿真与拓扑编辑器，保留原导入路径，不作为本机自动回归。新增单测按 `test_*.py` 放入 unit，涉及启动节点的脚本放到对应目录并登记独立域。

## game_1 并入时的验证记录

本次以 `d5f24a5` 之后的本地导航、重试和对抗改动为基础。编译环境为 ROS 2 Jazzy、ONNX Runtime CPU 1.23.2。以下测试不需要底盘或相机上电。

| 项目 | 复跑入口 | 观察结果 |
|---|---|---|
| 导航与决策 | `./verify.sh` | 135 项单元、策略与抢占测试通过，另有 11 项串口测试通过。合成点云验证了连续通过、绕行、横穿等待、备用路线及取消 |
| 定位 | [定位测试](localization) | 建图保存、关键帧打点修正、突发输入 TF、误回环拒绝和短扫描初始化检查通过。6 个定位选择场景及 1 个边界场景通过 |
| 决策 | `./run.sh match-test` | 12 个场景、16 条分支、127 个检查点通过 |
| 历史对局 | [独立核账](strategy/audit_duel.py) | 对本机已有 4,000 局主试验和 1,200 局压力试验核对配对和分数。完整回放样本按 [对抗说明](../docs/duel/README.md) 重新生成 |
| 固件接口 | [可选 C 联调](../docs/USART2.md) | 虚拟串口与旧 C 模拟 CAN 通过，BR 1ffffd3 的麦轮解算五组通过 |
| 视觉发布快照 | `./run.sh vision-test` | 从 Git 暂存树独立提取并编译，最新帧采集、旋转方块、合成 RGB-D 位姿、无深度拒绝、真实样本推理及 ROS 2 消息回读通过 |
| 迁移一致性 | [compare.py](../vision/compare.py) | 从本地 diagnostic_* 取 24 个单帧，用同一 ONNX 分别执行原版和移植版。24 帧都有分割实例，22 帧有位置及方向，2 帧两版都无解。实例数、坐标系和 poses 完全一致 |

单帧比较不含跟踪历史、帧率和时间字段。没有独立位姿真值，无法用这组结果推断实车精度。相机原始录制、比赛地图、构建产物和本机设置没有随代码发布。
