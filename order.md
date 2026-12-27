# BR 上位机运行手册

**当前只输出速度预览，不直接驱动底盘。** 所有短命令均在工作空间根目录执行。每个新终端先进入目录。脚本会加载 ROS 环境。

```bash
cd ~/up_ws
./run.sh
```

## 常用入口

| 操作 | 短命令 | 主菜单 |
|---|---|---|
| 采集地图，启动 MID-360、LIO 和 PGO | `./run.sh map` | 1 |
| 自动导航预览 | `./run.sh nav` | 2 |
| 打点、标定、推算、编辑 | `./run.sh points` | 3 |
| 保存地图和回环修正点 | `./run.sh save` | 4 |
| 查看选源状态 | `./run.sh status` | 5 |
| 选择已核验目标或取消 | `./run.sh goal` | 6 |
| 仅调试已有地图定位，不回退 | `./run.sh loc` | 7 |
| 本机 TCP 自测 | `./run.sh link` | 8 |

### 参数只改一处

默认值见 [settings.sh](settings.sh)。个人参数放在不会上传的 settings.local.sh。以下仅在首次配置时执行，文件已存在则直接编辑。

```bash
cp -n settings.sh settings.local.sh
nano settings.local.sh
```

| 变量 | 默认值 | 选择 |
|---|---|---|
| SITE | school | school、test、match。对应 maps 下各自目录 |
| TEAM | red | red、blue |
| START | ground1 | ground1、ground2、l1 |
| MODE | auto | auto 优先重定位，slam 强制在线建图导航，localization 仅定位 |
| SENSOR | true | true 启动 MID-360，false 使用外部传感器话题 |
| CAMERA | false | true 同时启动 D435 对齐深度流。未接入避障 |
| ICP_TIMEOUT | 5.0 | 启动等待秒数 |
| MAX_ERROR | 0.03 | 标定拟合与独立检查最大残差，米，须实测调整 |

检查 [MID-360 网络配置](src/livox_ros_driver2/config/MID360_config.json)、[底盘外参](field/robot.yaml) 和 [IMU 单位](src/FASTLIO2_ROS2/fastlio2/config/lio.yaml)。当前假设雷达固定在车头前方 0.35 m、高 0.70 m、下倾 15°。若雷达随机构升降，必须另接动态外参。静止 IMU 模长约 1 时乘 9.81，已为 m/s² 时将 imu_acc_scale 设为 1.0。切换场地或模式前先结束旧进程，避免同名节点同时运行。

## 第一次建图与打点

1. 终端 A 运行 `./run.sh map`，启动时静止。终端 B 打开 `./run.sh points`。本节的编号是**打点子菜单**编号。
2. 将 BR 停在一个操作位，保持约 1 秒。选 1，按编号选择接货、登台、建塔、启动位或自定义目标。每次必须看到确认。少于四帧、窗口短于 0.28 秒、最新帧过期、位移超过 2.5 cm 或转角超过约 2° 时拒绝。选 2 查列表，3 删除，0 离开菜单。关闭菜单仍保留当前 PGO 进程中的点。
3. 回到熟悉区域，确认回环后停车。子菜单 4 或 `./run.sh save` 保存，成功后再 Ctrl+C 停止建图。要求目标目录为空。旧图仍需保留时，先改 SITE 或手动归档旧目录。保存文件见下表。
4. 手持扫图时系统没有真实底盘参考点，只能用固定几何做标定。不能把手持姿态当作机器人停车姿态。
5. PGO 默认时间间隔严格大于 60 秒，短路线可能没有回环。保存使用当时已完成的优化，检查 waypoints.yaml 的 loop_count。保存后继续运行的回环、离线 HBA 不会回写旧文件。

| 文件 | 用途 |
|---|---|
| map.pcd | 全局优化点云 |
| patches/、poses.txt | 关键帧和优化后位姿 |
| waypoints.yaml | 关键帧号、时间、相对底盘变换及当前地图坐标 |
| alignment.yaml | 标定矩阵及绑定的 PCD 指纹 |
| candidates.json | 现场推算的 field 和 map 候选，已有同名实测时另列 measured_field |
| field_points.json | 旧 CSV 标定入口输出的实测节点，无连接边 |

## 用少量点推整场目标

前提是已在校内整理好 field 目标或已知相对尺寸。坐标 X 指向蓝方，Y 指图纸北方，Z 向上，原点在理论场地中心地面投影。field 下用底盘参考点，位置单位米，菜单输入航向为度，文件中角度为弧度。

- **整理校内模板**。子菜单 9 输入所选队色、启动格的实测底盘位姿。每个启动位置分别录入。11 添加已知操作位。10 输入西北塔中心到停车中心的距离及车头朝向塔心的 yaw，按南北、东西反射生成四个候选。仅适用于结构对称且车头朝塔的操作方式。先检查边缘余量、机械臂可达性和障碍。理论尺寸见 [catalog.yaml](field/catalog.yaml)。
- **换场地**。已有新 PCD 时选 5，输入两个相距至少 1 m 的拟合点和至少一个不共线独立检查点。可选标称 L2 角点并输入其地图坐标，也可选择有同名记录的实测停车位，自动读取回环后的坐标。菜单不会把平台角点当作停车位。选点时角点为上表面角点；中央基座顶部需用中心轴定位。每轮按屏幕实时编号选取，不要背序号。
- **已有定位工装时**。12 选一个同名停车位，利用其已知朝向与位置求变换，再用一米之外的独立点校验。人工大致摆放优先选 5。两种方法都要求已经重力对齐，只求偏航和平移，不缩放。
- **导出**。检查误差并输入 SAVE 后自动换算。6 可重新生成全部目标。7 导入选中的候选，8 在确认实际双向通行后连接同层节点。改写前会备份旧文件。载入新图前重启导航。禁止把校内未验证区域直接当作可通行边。

## 导航与重试

1. 检查 field/start_poses.yaml 与 field/topology_map.json。首次运行它们为空，需填入真实数据。无图模式也要有启动位姿和已验证路线。
2. 机器人放在指定位置，保持静止。终端 A 执行 `./run.sh nav`。终端 B 执行 `./run.sh status`。waiting 等待，localization 为已有地图，slam 为在线 PGO，blocked 需要检查后重新初始化。
3. 终端 C 执行 `./run.sh goal`。菜单会检查规划、控制就绪。输入 1 取消，其他编号按列表选择。速度只发往 /br/preview/cmd_vel。
4. 短暂占道时先停车等待，2 秒内连续 3 帧清空自动继续原段。车身边界障碍、持续占道、定位过期或位姿突变锁停后，先核查现场，再下发新目标。搬回重试区前停止旧任务、退出导航并选择新 START。不要在行驶中重设原点。

## 构建和自测

本机已建好。新电脑先准备 Ubuntu 24.04、ROS 2 Jazzy、colcon、Livox SDK2、PCL、Eigen、yaml-cpp、Boost、TBB、ROS 消息与驱动依赖、Python NumPy、SciPy、PyYAML、NetworkX、pytest。D435 另需 realsense2_camera。prepare 脚本依赖 Git 和已配置 Jazzy 的 APT，下载 Sophus 和 GTSAM 到 .deps，不修改系统。GTSAM、地图、日志和构建产物不随 Git 上传。

```bash
cd ~/up_ws
./prepare.sh
./build.sh
./verify.sh
```

验证使用本机 ROS 域 162～169、171，确保这些域空闲。测试不启动传感器或实体底盘。只有手动调试 ROS 工具才需要加载 env.sh，每条 echo 命令可用 Ctrl+C 结束。

```bash
source env.sh
ros2 run tf2_ros tf2_echo field base_link
ros2 topic echo /br/preview/cmd_vel
ros2 topic echo /br/planner_ready
ros2 topic echo /br/controller_ready
ros2 topic hz /livox/lidar
ros2 topic hz /livox/imu
```

CSV 标定备用入口，仅在没有 alignment.yaml 时使用。复制 [列格式示例](field/points.example.csv) 后换成真实测量值。示例是合成数据，不能用于实车。默认示例为 school。

```bash
source env.sh
ros2 run br_bringup calibrate maps/school field/points.csv --max-error 0.03
```

## 锁停时看哪里

在导航预览终端查找 `[锁停]`。控制器先发布零速度，每次锁停只报一次，随后保持零速度。日志带当前路径段的发送标识、运动模式和该段最近一次有效的 field 位姿。尚无有效位姿时显示“暂无”。

- 车身范围命中时，查看最近命中点在 base_link 中的 X、Y（前正、左正，单位米）、最近侧边、距中心距离、框内点数和点云年龄。判定使用正方形边界，距离只用于说明位置。命中点可能来自自身结构，不能仅凭点数判断实物类别。
- TF 异常时，查看 field → base_link 查询报错或数据年龄。map → odom 对应全局修正，odom → body 对应前端里程计。逐段年龄是锁停时再次查询的快照，静态 TF 只报告查询失败。两段都旧时应结合传感器话题进一步排查。
- 位姿突变时，查看参考位姿、当前位姿、间隔及超过阈值的水平距离、高差或最短航向差。参考位姿来自控制器的运动进展检查，可能早于上一帧。
