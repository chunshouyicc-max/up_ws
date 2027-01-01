# BR · ROBOCON 2027 上位机

**[第一次遥控建图与打点，从这里开始](START_HERE.md)**

本工程使用 Ubuntu 24.04 和 ROS 2 Jazzy。BR 从固定启动位出发，通过 MID-360 建图、定位、在 field 下规划同层路线，并计算麦轮三轴速度。默认只预览。D435 天空方块识别可独立显示或发布 ROS 2 观测。比赛决策、机构动作和行走尚未完成实车闭环验收。

**[现场操作与全部菜单](order.md) · [测试索引](tests/README.md) · [W5500 UDP 草案及旧串口接口](docs/USART2.md) · [工程选型和回环约束](docs/engineering.md)**

## 蓝方分层导航预览

[一键建图录包与分层路线](order.md#auto-routes) · [合成场地实验](docs/field_routes.md)。保留 12 个固定停车位，另加可选 13 号 L1 爬楼准备位。地面到 L1 的单向坡道只输出空载预览，未接动力或 L2 爬楼。

## 从这里开始

已装好依赖的机器进入仓库根目录执行。新机器先按 [构建环境](order.md#build) 准备，视觉依赖见 [D435 操作](order.md#vision)。导航和视觉可分别构建。

```bash
./build.sh
./verify.sh --all
./run.sh
```

| 任务 | 入口 | 验证边界 |
|---|---|---|
| 建图打点、换场 | [建图](order.md#mapping) → [关键帧打点](order.md#record) → [field 标定](order.md#align) | 保存时按同一份优化位姿生成点云和打点。需独立实测检查点 |
| 定位和导航 | [路线配置](order.md#graph) → [导航](order.md#nav) | 默认 lio.yaml。实验配置、短扫描初始化和回环保护见工程说明。单包首尾间距不代表实车落点 |
| 全向 LOS 与绕行 | [控制对照](docs/motion_comparison.md) · [导航点云](docs/local_navigation.md) | 同层通行、方向避障、前后爪操作位。跨层和防跌落需另验 |
| 暂停和搬运重试 | [无动力演练](docs/retry.md) · `./run.sh retry-test` | 旧目标失效，新会话验证定位。宽范围重定位只用于有图演练 |
| BR 自主判断 | [任务状态机](docs/BR比赛任务状态机.md) · [双机战术](docs/ROBOCON2027_双机对抗战术.md) · [整场策略](docs/BR整场对抗策略.md) | [12 个脚本场景](docs/BR对抗仿真结果.md) 与 [决策仿真](docs/BR自主决策仿真.md)，不驱动机构 |
| 180 秒动态对抗 | [配对实验](docs/duel/README.md) · [复盘文件](docs/duel/replay.html) | 下载 HTML 到本地打开。统计只解释仿真模型内表现 |
| 下位机 | [W5500 UDP](docs/USART2.md) · `./run.sh mechanism-test` | 普通预览与串口隔离。固件组完成接管和停车验收后才可做动力联调 |
| 天空方块 | [game_1 YOLO](vision/game_1) · `./run.sh vision` · `./run.sh vision-ros` | ONNX CPU 分割、RGB-D 平面初始化和可见面 ICP。默认输出相机坐标，标定后增加底盘系位姿，未自动控制抓取 |

## D435 车载标定

下载 [A4 横向 ChArUco 板](vision/BR-Charuco-A4.pdf)，按 [测量、标定和精度验证](order.md#calibration) 操作。菜单 29 采集，30 求解，配置通过验收的外参后菜单 27 额外发布 `/br/vision/game1_base`，31 回放，32 统计实物误差。本车标定数据只保存在本地。

## 运行关系

- 建图时同步处理点云和里程计。停车窗口在连续 odom 内平均位置和同半球四元数。相对位姿为 inverse(odom_from_key) × odom_from_base。保存时以同一份关键帧优化结果生成 PCD 和 map_from_key × key_from_base。
- 导航时按 site、team 和 start 取固定启动位。有校验匹配的地图则尝试已有地图配准。通过两次 ICP 和初始位姿检查后使用它。文件缺失、地图指纹不符、载入失败、ICP 拒绝或启动超时则使用 PGO。严格定位模式不回退。
- 启动要求至少三帧新鲜同步里程计，跨度至少 0.15 秒。此时移动超过 5 cm 或 4° 会阻止初始化。在线 SLAM 的 field_from_map 由已知启动位姿和同步的底盘位姿求得。运行中禁止擅自重设启动位置。
- 候选 TF 走独立话题，只有 selector 向公共 TF 发布 map → odom。整链为 field → map → odom → body → base_link。body 为 IMU，body → livox_frame 为雷达外参。未解决精确外参或没有独立场地检查时不得把算法成功标志当作实车发车许可。

## 代码入口

| 目录 | 功能 |
|---|---|
| [br_bringup](src/br_bringup) | 启动、定位选源、打点菜单、坐标推算和 [USART2 通信](docs/USART2.md) |
| [FASTLIO2_ROS2](src/FASTLIO2_ROS2) | LIO、PGO、ICP、HBA、ROS 服务 |
| [livox_ros_driver2](src/livox_ros_driver2) | MID-360 驱动 |
| [multi_robot_navigation](src/multi_robot_navigation) | 现场拓扑图和控制预览 |
| [vision](vision) | game_1、YOLO 权重、D435 观测输出及同帧对比 |
| [field](field) | 理论参考点、启动位姿、拓扑、安装参数 |
| [tests](tests) | 合成数据验证，不能替代实机验收 |

本仓库使用源码快照，保留各组件许可证。[FASTLIO2_ROS2](https://github.com/liangheming/FASTLIO2_ROS2/tree/7baa59f7339ba88ce3b646fe35b23f61031c5d3f) 和 [Livox 驱动](https://github.com/Livox-SDK/livox_ros_driver2/tree/4a1def929e5b59c7a8122d19fce6efba581ce9f7) 包含本地适配。旧项目的启动文件仅供参考，BR 请使用统一入口。没有打包已有比赛数据、个人设置或下位机代码。
