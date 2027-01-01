# BR 上位机实车测试手册

[W5500 UDP 与机构测试](#mechanism) · 电控选型已改为 W5500。原 USART2 仅为历史台架入口，不能用于当前板端行走。

[打印标定板](vision/BR-Charuco-A4.pdf) · [外参与精度验证](#calibration) · [视觉部署](#vision) · [回归检查](#build) · [串口协议](docs/USART2.md) · [暂停与重试](docs/retry.md) · [对抗复盘](docs/duel/README.md)

**默认仅预览。** 菜单 2 发布到 `/br/preview/cmd_vel`，现场首测由遥控手操车。菜单 21 和 22 是独立的串口路径，固件和急停未验收前不要启用行走。重试与对抗演练不接电机。视觉仅输出相机观测。未提供经实车验收的防跌落保护。

首测在蓝方地面遥控从启动位到坡前，再沿安全路线返回观察回环。只打 1 和 2，没有途经点。后续导航示例仅在两点同层且直线双向可通行时使用。

| 现在要做的事 | 从这里开始 |
|---|---|
| 新电脑首次运行 | [构建与离线检查](#build) |
| 第一次车载建图到导航 | [现场准备](#prepare) → [建图](#mapping) → [打点和保存](#record) → [标定](#align) → [连边](#graph) → [导航](#nav) |
| 地图、启动位姿和路线均已准备好 | [启动定位与导航](#nav) |
| 无图、换场地、搬车重试 | [换场与重试](#retry) |
| 核验半场边界、点云与绕行 | [实测区域](#area) → [验收导航点云](#local) → [原理和测试](docs/local_navigation.md) |
| 车不走、锁停、看不到点 | [排查](#trouble) |

## 命令速查

每个新终端先执行 `cd ~/up_ws`。短命令自动加载 ROS 环境。输入 `./run.sh` 可看到当前参数和主菜单，选一次就执行，选 0 退出。**主菜单 3 进入打点子菜单，打点子菜单与主菜单独立编号。** 1～12 号固定，13 号可选，场地管理中的候选和连边列表动态编号，按屏幕显示的名称选择。

| 主菜单 | 直接运行 | 作用 |
|---|---|---|
| 1 | `./run.sh map` | 车载建图，启动 LIO 和 PGO |
| 2 | `./run.sh nav` | 根据 MODE 启动导航预览 |
| 3 | `./run.sh points` | 12 个固定任务停车位及可选 13 号爬楼准备位 |
| 4 | `./run.sh save` | 保存当前 PGO 地图和修正后的点 |
| 5 | `./run.sh status` | 观察定位来源 |
| 6 | `./run.sh goal` | 发一个目标或取消 |
| 7 | `./run.sh loc` | 严格使用已有地图，仅定位，不回退 |
| 8 | `./run.sh link` | USART2 虚拟串口自测，成功打印 PASS，不连接 BR |
| 9 | `./run.sh drive-test` | 麦轮上下位机离线验证，包含 C 代码、模拟 CAN 和本机 TCP |
| 10 | `./run.sh drive-preview` | 旁听当前 LOS 预览，显示模拟底盘回传，不向物理设备发送指令 |
| 11 | `./run.sh compare` | 复跑 [修改前后对比](docs/motion_comparison.md)，不启动 ROS 节点 |
| 12 | `./run.sh area` | 生成或检查本场地、本队色的边界文件 |
| 13 | `./run.sh bypass-test` | 合成点云闭环绕障、横穿、备用路线和取消测试 |
| 14 | `./run.sh cloud-bench` | 本机点云与局部地图分阶段耗时测试 |
| 15 | `./run.sh retry` | [暂停与搬运演练](docs/retry.md)，先核对地图和回区条件 |
| 16 | `./run.sh retry-test` | 合成 MID-360 测试 auto、odom、slam、wide 四种会话 |
| 17 | `./run.sh preflight` | 只读检查，按报告处理缺失项 |
| 18 | `./run.sh match-test` | M01～M12 决策演练，单场可追加 M10 |
| 19 | `./run.sh duel` | 离线双车对抗，复盘输出到 log/duel/ |
| 20 | `./run.sh serial-check` | 仅失能帧，需连接固件，详见附录 A.2 |
| 21 | `./run.sh serial-nav` | 发布串口专用速度，不自动打开串口 |
| 22 | `./run.sh serial-drive` | 实车串口桥，需授权，先看附录 A.2 |
| 23 | `./run.sh vision-model` | 校验随仓库提供的 YOLO 权重 |
| 24 | `./run.sh vision-build` | 构建 C++ 视觉程序与原生测试 |
| 25 | `./run.sh vision-test` | 无硬件位姿、推理及 ROS 2 通信检查 |
| 26 | `./run.sh vision` | 独占 D435，现场画面及位姿显示 |
| 27 | `./run.sh vision-ros` | 独占 D435，无窗口发布 JSON |
| 28 | `./run.sh vision-replay` | 输入已保存的单帧 RGB-D 目录，输出 JSON |
| 29 | `./run.sh calib-capture` | 采集 ChArUco 拟合与检查图像 |
| 30 | `./run.sh calib-solve` | 读取实测 CSV，求解并独立验收 |
| 31 | `./run.sh vision-base` | 带标定的单帧底盘系回放 |
| 32 | `./run.sh calib-check` | 用真实方块中心统计 60 帧误差 |
| 33 | `./run.sh point-status` | 实时监看底盘位姿、关键帧和回环，回车结束 |
| 34 | `./run.sh field-menu` | 独立的 field 标定与拓扑管理 |
| 35 | `./run.sh map-bag` | 建图并同步录包 |
| 36 | `./run.sh bag` | 独立录包 |
| 37 | `./run.sh routes` | 生成场地专属标定、分层栅格、路线图 |
| 38 | `./run.sh approve-routes` | 按边核验 |
| 39 | `./run.sh route-nav 4` | 空载预览到 4，交互方式可另选编号 |
| 40 | `./run.sh route-sim` | 无硬件仿真与轨迹图 |
| 41 | `./run.sh mechanism-test` | UDP + 多轴仿真 |
| 42 | `./run.sh mechanism-shadow` | 独立机构 TF 与点云过滤观测 |
| 43 | `./run.sh udp-bench` | 仅回环地址的 W5500 模拟桥 |
| 44 | `./run.sh filtered-replay` | 固定传感器过滤回放建图 |

下文的终端 A 运行主进程，终端 B 操作菜单，终端 C 检查数据，终端 D 监听到点反馈。路线中的点名用代码字体标出。需要同时观察多个话题时再开终端。运行原生 ROS 命令的终端先执行 `source env.sh`。持续输出的命令用 Ctrl+C 结束后再执行下一条，别误关 A。

<a id="prepare"></a>
## 1. 现场准备

### 1.1 配置这次测试

在 B 执行。已有个人配置时直接编辑，保留原值。

```bash
cd ~/up_ws
cp -n settings.sh settings.local.sh
nano settings.local.sh
./run.sh
```

公共默认值在 [settings.sh](settings.sh)，个人覆盖文件不上传。保存后重新启动脚本才会读取新值。第一次先核对菜单首行，再按 0 退出。

| 变量 | 首测值 | 用途 |
|---|---|---|
| SITE | school | 地图目录，可选 school、test、match |
| TEAM | blue | red 或 blue，决定启动位姿键，不自动镜像整张图 |
| START | ground1 | ground1、ground2 或 l1，区分两个地面格和 L1 重试区 |
| MODE | auto | auto 优先重定位，slam 强制在线 SLAM，localization 仅定位 |
| PAYLOAD | empty | 空载 1.0、earth 后双大地 0.65、sky 前单天空 0.75。按倍率下调速度、加速度、jerk 和对应旋转上限。均为待实测预览值，只在启动时读取 |
| SENSOR | true | 启动 MID-360，使用外部数据时为 false |
| CAMERA | false | 先单测雷达，true 启动 D435 对齐深度流。配置实测光学外参后，导航时另启深度点云融合 |
| ICP_TIMEOUT | 5.0 | 有稳定里程计后等待 ICP 的秒数 |
| MAX_ERROR | 0.03 | 菜单标定的拟合和检查最大三维残差，米。调试初值，非定位精度承诺 |

**通过条件**为首行显示正确场地、队色、启动格、模式及传感器。原样保留 `settings.sh` 即可使用默认配置。

### 1.2 查网络、机械安装和保存目录

上电前确认遥控接管和实体停车手段有效，清空测试路线。雷达接有线网，D435 另接 USB 3。首测先禁用其他能向底盘发送运动命令的程序。

```bash
ip -br -4 addr
ip route get 192.168.1.3
ping -c 4 192.168.1.3
ls -A maps/school
df -h .
```

- 按仓库的 [MID-360 配置](src/livox_ros_driver2/config/MID360_config.json)，主机地址为 `192.168.1.66`，雷达为 `192.168.1.3`。确认路由走雷达网口、源地址正确。实际 IP 不同时先核对设备和配置。最终以第 2 步持续收到点云和 IMU 为准。
- [robot.yaml](field/robot.yaml) 按 [BR3.0 左前、右后轮轴基准外参](docs/BR3_extrinsics.md) 前移 160.187 mm、左偏 0.784 mm、高 625.957 mm、下俯 15°，首次打点前务必在正常行驶高度复测。核对车载刚性安装。若升降会改变雷达与底盘的相对位置，先固定机构，动态外参未接通前不做升降导航。
- 新图保存目录应为空。若已有文件，先归档整套地图或切换到空的 SITE。已有地图直接导航时保留原目录。确认磁盘有足够空间同时存放 PCD 和关键帧。

### 1.2.1 BR3.0 实车外参复核

按 [四轮和升降复核](docs/BR3_extrinsics.md) 检查车架及四个轮轴。STEP 中最大轴高差约 9.92 mm，不能推断实车悬空，也不应直接补偿 TF。底盘基准为轮心矩形中心投影，轴距 340 mm、轮距 408 mm。雷达接头朝后，固定正常行驶高度；测安装底面中心到地面的垂距 H（mm），15° 时名义 H≈580.56。雷达点云原点 Z（米）=(H + 47 cos(15°))/1000。若只改变整体高度，在启动前修改 field/robot.yaml 中 base_from_lidar 第三项。若支架角度或前后升降状态变化，要重新确定全部安装参数，不能仅改 Z。保持驱动额外外参为零，旧打点不可直接混用。

### 1.3 录入已知启动位姿

`field` 原点为完整场地理论中心的地面投影。+X 从红方指向蓝方，+Y 指向图纸北方，+Z 向上。车头朝 +X、+Y、−X、−Y 时 yaw 分别为 0°、90°、180°、−90°。位置取底盘中心在支撑面上的投影。地面、L1、L2 的标称 Z 分别为 0、0.6、0.9 m。

1. 在地面启动位固定车身，实测相对场地基准的底盘中心和车头方向。记录摆放标记，后续每次复位都要能重现。
2. B 执行 `./run.sh field-menu`，核对显示的启动位为 `blue_ground1`。选 **9 录入启动位姿**，按空格输入 `x y z yaw`。前三项用米，航向用度。核对回显后输入大写 `SAVE`，按 0 退出。
3. 执行 `cat field/start_poses.yaml`，确认对应键有六个值，依次是 XYZ、Roll、Pitch、Yaw。菜单将前两个角设为零，航向转为弧度。朝北应约为 1.5708。

**注意**，9 保存的是已知的 field 先验。第 3 步还要在打点屏用 1 记录同名实测停车点，随后用场地管理的 7 导入导航图。单独录启动位姿不会创建导航节点。

<a id="mapping"></a>
## 2. 启动建图并验收传感器

正式采集使用菜单 35。只建图不录包时可用 `./run.sh map`，两者只启动一个。见[分层路线](#auto-routes)。

终端 A 执行，保持 BR 静止数秒。不要同时运行 nav、loc 或另一份雷达驱动。

```bash
./run.sh map-bag
```

终端 C 依次执行以下检查。查看频率或 TF 时观察数秒，按 Ctrl+C 结束单项观察。

```bash
source env.sh
ros2 node list
ros2 topic hz /livox/lidar
ros2 topic hz /livox/imu
ros2 topic echo /livox/imu --once --field linear_acceleration
ros2 topic hz /fastlio2/lio_odom
ros2 run tf2_ros tf2_echo base_link livox_frame
ros2 run tf2_ros tf2_echo map base_link
```

| 检查 | 通过条件 | 不通过先查 |
|---|---|---|
| 进程 | 驱动、lio_node、pgo_node 在运行，没有重复实例 | 环境加载、旧进程、传感器开关 |
| 传感器 | 默认点云约 10 Hz、IMU 约 200 Hz，连续更新 | 网口、IP、供电、点云是否为 Livox CustomMsg |
| IMU | 静止三轴模长在换算后接近 9.81 m/s²，无持续 `IMU initialization rejected` | [lio.yaml](src/FASTLIO2_ROS2/fastlio2/config/lio.yaml) 中原始模长约 1 用 `imu_acc_scale: 9.81`，约 9.81 用 `1.0`。修改后重启 |
| 里程计和 TF | 时间戳推进，静止无明显漂移，缓慢移动时方向连续 | 静止初始化、点云时间戳、安装外参 |

正常名义安装时，第一条 TF 的 XYZ≈(0.160187, 0.000784, 0.625957) m、RPY≈(0,15,0)°。只核对参数生效，实车仍需检查水平地面和转动中心。

建图 TF 为 `map → odom → body → base_link`。此时还没有 `field → map`，不要拿 map 的 XYZ 直接与启动位姿比较。

可选执行 `rviz2`，Fixed Frame 设为 `map`。添加 TF、PointCloud2 的 `/fastlio2/world_cloud` 和 `/fastlio2/body_cloud`、Path 的 `/fastlio2/lio_path`、MarkerArray 的 `/pgo/loop_markers`。运动时检查墙面和平台有没有明显重影。前端点云累积显示仅用于观察，标定用最终保存的 PCD。

<a id="record"></a>
## 3. 车载打点、回环和保存

A 保持运行，B 执行 `./run.sh points`。主菜单 3 直接进入一屏式打点。C 可单独启动 `./run.sh point-status`。当前列表固定为蓝方 ground1 与 l1 两个启动格，即使本次 START=l1，12 仍是重试位。切换红方后只切换启动键前缀，不镜像坐标。

| 按键 | 固定点名 | 车停在哪里 |
|---|---|---|
| 1 | blue_ground1 | 蓝方地面启动格 |
| 2 | G_ramp_in | 准备上坡，车身仍在地面 |
| 3 | L1_ramp_out | 上坡后交界区域 |
| 4 | L1_private_N | L1 蓝方上侧私有塔停车位 |
| 5 | L1_private_S | L1 蓝方下侧私有塔停车位 |
| 6 | L1_public_N | L1 上侧公共塔停车位 |
| 7 | L1_public_S | L1 下侧公共塔停车位 |
| 8 | L2_NW_work | L2 左上塔停车位 |
| 9 | L2_NE_work | L2 右上塔停车位 |
| 10 | L2_SW_work | L2 左下塔停车位 |
| 11 | L2_SE_work | L2 右下塔停车位 |
| 12 | blue_l1 | 蓝方 L1 启动重试位 |
| 13 | L1_climb_in | 可选，L1 对正台阶的爬楼准备停车位，不发爬楼命令 |

**每项只输编号，再按回车。** 4～11 均把车停在真实搭塔准备位置，摆好实际作业朝向。记录的是底盘中心和车头姿态，不输入塔中心，不再加减夹爪距离。每塔只保留一个实测姿态，换前后爪不会自动生成另一面。编号按图纸方向，和采集顺序无关。

- 屏幕约每 0.5 秒刷新，显示 map 下底盘 XYZ（米）、Roll/Pitch/Yaw（度）、时间戳、关键帧编号及总数、回环数、采样窗口和已录数量。等待“已稳定”后再按编号，成功显示“已确认”和本次位姿。未连接时各项为“未知”。数据过期时不可把最后一帧当成新位置。
- **L** 看明细，回车返回。点名按固定任务编号列出。回环后再查，坐标由优化后的关联关键帧重算。
- **R → 原编号 → REPLACE** 在新位置重打，先看原位姿。停车检查失败会保留旧点。重名数字不会覆盖。通信超时后先按 L 核对时间戳。
- **D → 编号 → DELETE** 删除在录点。**S** 保存本次地图和已录点，允许不足 12 个。**0** 退出界面，不自动保存。管理字母大小写均可，确认词使用大写。


打点采用最多 0.60 s 的最近窗口，至少 4 帧、跨度至少 0.28 s，帧间隔不超过 0.22 s。相对最新帧移动超过 2.5 cm、旋转超过约 2°、数据过期或重名时拒绝。未收到确认先按 L，避免重复提交。退出菜单不丢在录点，**退出建图进程会丢失未保存的点**。

### 3.1 走完闭环

短测从地面启动位到坡前可返回。半场标定先连续完成 1→2→3，再在 L1 复访固定结构，回环不是标定条件。保持运动平稳，尽量重复观察相同固定结构。若后续要标定 L2，需要在同一张连续地图中实际观测到相应特征。不要为了看全平台冒险接近边缘，也不要在建图中搬车跨层。只有两个地面点且无独立检查基准时，先保存并暂缓标定。

[回环配置](src/FASTLIO2_ROS2/pgo/config/pgo.yaml) 要求候选时间差**超过 60 秒**、搜索半径 1 m，还要有新关键帧且通过 ICP。仅原地等够时间不保证回环。观察 RViz 回环标记，回到起点停车并等待优化稳定，记录实际返回偏差。

### 3.2 保存并检查文件

B 选 **S 保存地图**，或退出打点菜单执行 `./run.sh save`，二选一。保持 A 运行，在终端 C 执行下列检查。

```bash
ls -lh maps/school/{map.pcd,poses.txt,waypoints.yaml}
wc -l maps/school/poses.txt
find maps/school/patches -name '*.pcd' | wc -l
python3 - <<'PY'
import yaml
from pathlib import Path
d = yaml.safe_load(Path('maps/school/waypoints.yaml').read_text())
print('坐标系', d['frame'], '回环数', d['loop_count'])
for name, point in d['points'].items():
    print(name, '关键帧', point['keyframe'], 'XYZ', [r[3] for r in point['map_from_base'][:3]])
PY
```

**通过条件**为保存服务返回成功，三个文件非空，位姿行数与关键帧 PCD 数量相同且大于零，本次实测点名齐全，坐标系为 map。若 `loop_count` 为 0，说明保存成功但尚未验证回环修正。若需补扫，保留 A 进程，另行归档这次输出后再保存。目录非空时脚本拒绝覆盖。

确认无误后，B 按 0 退出菜单，A 按 Ctrl+C 停止建图。每个点都保留了相对关键帧的 `key_from_base`。保存时用该关键帧当时的优化位姿计算 `map_from_base`，与地图采用同一批位姿。之后的回环或离线 HBA 不会自动回写已保存文件。

<a id="auto-routes"></a>
## 3.3 从同一张地图生成分层路线并演练上坡

**边界**　此入口供校内空载、遥控、无动力预览。只发布 /br/preview/cmd_vel，不接 USART2。只支持地面到 L1 单向上坡，不包含下坡、L1 到 L2 爬楼、坡道制动、载荷或硬件防跌落。不要把预览速度转发给电机。普通 nav、serial-nav 仍使用第 4～6 节的同层方案。两套入口不能同时运行。

### A　一次启动建图和 MCAP

```bash
cd ~/up_ws
./run.sh map-bag
```

菜单 35 由同一个 launch 启动驱动、建图、PGO 和 rosbag2。已用菜单 1 启动建图时，另开终端运行 `./run.sh bag`（36）即可，不要再开第二套建图。检查磁盘和网络，建议预留充分空间。少于 2 GiB 拒绝新开录包，但没有运行中自动腾空间功能。先确认录制器启动并订阅 /livox/lidar、/livox/imu，再开车。录包也包含 /fastlio2/lio_odom、/tf、/tf_static、/pgo/loop_markers。无回环时 markers 可以为零。打点服务和人工输入不靠 bag 恢复，必须另外按 S 保存。

每次录制使用 bags/场地/日期-时间-进程号，独立于 maps。打点完成后先 S，检查地图文件，再 Ctrl+C 结束建图，等待 metadata.yaml 和 MCAP 落盘。独立录制时也要正常结束录制终端。C 检查最新一包，确认起止时段及原始雷达和 IMU 的消息数。

```bash
cd ~/up_ws
source env.sh
ros2 bag info "$(ls -td bags/school/*/ | head -1)"
```

### B　遥控示教时要多做什么

1. 蓝方从地面实际启动位打 1。在坡道正前方的水平地面打 2，车头沿上坡方向。**2 和 3 必须在同一会话依次记录**，两点之间正向、平稳、连续通过，不要原地转圈、倒退、搬车或绕场。整车驶离坡面、车身仍沿驶离方向时打 3。两个端点都要有足够平地和刹停余量。重打 2 会改变关联关键帧，必须重走这一段后再重打 3。
2. 4～11 仍直接记录实际底盘位姿。12 为 L1 重试。可选 13 是 L1 上对正台阶、准备启动爬楼机构的停车位，不是 L2 出口，也不允许借它穿越台阶。不要为凑满点数搬车续图。无法连续观测时保留已有子集。
3. 沿未来希望通行的路线扫描地面和边缘。有实测启动先验时优先扫东面和北面或南面及坡顶地板；无先验的自动方案才需四面和顶面。临时物品或人员可能被当成固定障碍，缺少地面回波也可能使路线不可用。核对 field/robot.yaml 实际安装外参、空载尺寸，固定升降件。保存前检查回环、重影和关键帧连续性。

### 蓝方半场：两条邻边在线估计

1. 首次更新后先 `./build.sh`，停掉旧进程，新开终端。建图前执行 `./run.sh field-menu` → 9，录入实测 blue_ground1 底盘中心 field X Y Z（米）和车头 yaw（度），输入 SAVE。启动位置名称不等于实测坐标，未测不要填零。换场或更换启动工装要重新核对。
2. `./run.sh map-bag` 静止初始化，另一终端开 `./run.sh points`。先记录 1，再顺序记录 2，连续正向上坡，平稳驶离后记录 3。保持菜单或 `./run.sh point-status` 运行，沿安全路线分次观察 L2 东面与北面或南面。无需同时看见两面，也不用额外打角点。注意扫到坡顶周围水平地板。
3. 界面先显示启动先验。PRIOR 表示立面不足，PARTIAL 表示只有一个法向方向，仍显示先验。候选通过才显示由立面修正的估计。它不发布 field TF、不改变运动指令。每次新增关键帧、回环或重打点后按最新优化位姿重投影，在线最多抽取 60000 点。菜单暂停或退出不影响 PGO 建图。
4. 地面启动位给出高度和初始方向，在预期边附近搜索约 ±3°。每面至少 20 个降采样点、水平跨度 0.8 m、垂直跨度 75 mm，需同时有 X、Y 两组立面。按面均衡优化 XY 和 yaw。逐面 RMS、起点位置、坡前后高度和坡顶地面复核默认限 30 mm，yaw 修正不超过 0.05 rad。坡道使用 2→3 关键帧验证区域、升高和方向，不拿遥控轨迹当精确中心线。局部解仍可能误认相似直角，独立检查另一处固定结构。
5. 不强求闭环。若安全可行，越过 60 秒后从 L1 侧重新经过已扫过的固定结构，进入旧关键帧 1 m 内并产生新关键帧，等待后端检查。不要为回环搬车、靠近缺失区域或冒险下坡。不要在 2→3 中间绕行。回环计数为零也能求解。
6. 按 S 先保存地图，再从同一批完整优化数据重新求解。通过后生成 alignment.yaml 和 field_points.json。后者为 field 坐标候选，不含已核验边。若自动标定失败，保留 map.pcd、poses.txt、waypoints.yaml 和 patches，使用第 4 节人工核验，不要向非空目录重复保存。若在线状态与最终文件不同，以最终全图检查为准。无实测先验时仅在保存/生成路线时尝试原有四面方案；不满足条件不强行对齐。

### C　离线生成

停止建图后运行菜单 37。本机 Python 需要 open3d、scikit-image、NumPy、SciPy、Matplotlib、NetworkX、PyYAML，录包需 ROS 2 Jazzy 的 ros2bag 和 MCAP 存储插件。采用当前工程的 arena_v4.yaml，正式现场须重新核对图纸和实测尺寸。

```bash
cd ~/up_ws
./run.sh routes
```

- 输入为当前 SITE 的 map.pcd、poses.txt、waypoints.yaml。有实测启动先验时走上面的相邻面方案。无先验时用点 1 的底盘高程定地面，在 L1 和 L2 之间筛选平台立面，利用 3 m 对边间距投票、蓝方东南启动区或红方西南启动区消歧。三面联合优化 XY 和 yaw，第四面检查残差，另核对顶面高度。假设重力对齐，无缩放。四面参与候选选择，检查不能代替独立测量。每面至少 20 个点且沿边跨度超过 1 m。默认各面 RMS 和顶面高度差不得超过 3 cm；有已测启动先验时也检查位置和航向。不得只凭低残差放行对称错误。
- 蓝半场可能根本看不见 L2 背面。自动标定拒绝时，按第 4 节通过实测基准标定，再执行 `./run.sh routes --manual`。无需重新打任务点。只有地面、无足够独立基准时先保留地图和录包。
- 每次输出到独立 maps/school/routes-随机后缀/。**不要把这个目录中的 alignment.yaml 直接复制覆盖旧标定**。原有手动 topology_map.json 不变。检查 graph.json 的 issues、nodes、edges 和 routes.png。不可用的点仍保留原始记录。图中蓝色为可用点、红色为未开放或证据不足，浅绿为候选可行车心区，深灰为障碍，紫点为走过的关键帧，蓝线为同层候选，橙线为上坡。下图是合成例子。

![分层候选图](docs/blue_layers.png)

| 文件 | 作用 |
|---|---|
| alignment.yaml | 本批次 field_from_map、地图指纹和误差，自动模式的 fit_max_m 为三面 RMS 的最大值 |
| layers.npz | 2.5 cm 栅格，索引顺序 X、Y，原点 (-6,-6) m。按层保存高度、粗糙度、观测、支撑、最低上方表面、净高、障碍、规则区、净空、代价和可通行车心，trace 为 field 下底盘轨迹 |
| graph.json | 原任务编号对应的完整 field_from_base 和 XYZYaw、楼层、可用性、边路径和通行时间估算。flat 双向，up 仅 2→3 |
| routes.png | 候选几何示意。核对缺失半场、真实边界、坡道位置、转向空间和目标停车朝向 |

保留 12 个任务点，第 13 点可缺失。坐标换算为 field_from_map × map_from_base，关键帧另乘 body_from_base 修正雷达安装偏移。根据支撑回波、场地约束和空载 0.70 m 方形的外接圆加 5 cm 余量筛选车心。6.5 cm 内邻近回波可填小孔，真实孔洞必须纳入实测 exclude。没有上方回波的栅格记录 NaN，不能据此断定净空无限。1.50 m 是空载预览检查高度，实际设备和伸出机构需另核对。实测边界可通过菜单 12 配置；没有实测边界时用理论范围交集生成候选，必须现场复核。

同层按栅格代价搜索并做直线净空检查，不需要手动打转弯点。走过的关键帧附近代价较低，但不能穿过禁区。2→3 单独检查本方坡道投影、示教连续性、横向地板支撑、障碍、起止平地和坡度。关键帧水平间隔须小于 0.85 m，轨迹长度 1.3～8 m，约 20 cm 窗口升高比小于 0.48，明显急转、逆行或阶跃会拒绝。阈值是算法初值，不是底盘爬坡能力证明。公共区权限尚未接入，6、7 等点可能保持关闭。

### D　核验与运行

```bash
./run.sh approve-routes
```

菜单 38 输入上一步打印的 **routes-... 目录名**，只填实际核验过的边编号，空格分隔。例如现场确认地面和 L1 两段双向可行、坡道单向上行可行后，填写 `1-2 2-3 3-4`，核对后输入 VERIFIED。选择会整体替换本场地本队色的启用清单，原文件留备份。地图、打点、关键帧、外参、场地模型、实测边界、启动先验、路线或栅格变化时需重新生成并核验。

```bash
# A 车放回 1，空载，遥控手掌控底盘
./run.sh route-nav 4
# B
source env.sh
ros2 topic echo /br/route_status
# 另开终端取消
ros2 topic pub --once /nav_cancel std_msgs/msg/String "{data: cancel}"
```

菜单 39 输入**目标编号**，默认以 blue_ground1 为来源；若从 12 重试，设 START=l1。优先匹配本批次地图，失败会按固定启动位初始化，仅允许可信工装复位。没有手填启动先验时使用该批次的实测启动位。RViz Fixed Frame 选择 field，添加 Path /br/route_path，Durability 选 Transient Local。检查 /br/preview/cmd_vel、/br/position_source 和 /br/route_status。预期状态依次 1-2 flat、2-3 up、3-4 flat、完成 4。遇到障碍、明显偏离、感知过期或位姿跳变时停止预览，查因后重新复位。此独立模式不支持旧调度器的自动绕障、行驶中改目标或动力输出。

### E　复跑仿真

```bash
./run.sh route-sim
./verify.sh --all
```

菜单 40 使用独立合成场地，查看 log/field-sim-*/trajectory.png 和其中 maps/school/routes-*/simulation.csv。完整测试另含真实 ROS 2 话题闭环和 MCAP 落盘检查。合成坡道方向、深度、可见性和动力学不代表实际赛场。平移损失仅是速度比例扰动。详见 [跨层实验](docs/field_routes.md)。

<a id="align"></a>
## 4. 人工标定或复核 field 并换算全部目标

自动标定通过后先按 [现场入口第④步](START_HERE.md) 核对地图指纹与全部实测点。独立复测远处固定基准，核对方向与实际层高。自动输出的 check_max_m 包括启动位和高度检查，不是独立全场定位精度。若已通过，不必用人工标定覆盖。若提示地图已保存但 field 未完成（单独 save 返回 3），原地图无需重扫即可尝试以下办法。人工标定后使用 routes --manual，避免重新走自动分支。

执行 `./run.sh field-menu`（主菜单 34）。本节的数字只在场地管理中有效，先核对当前地图目录。每次只选择下面一种标定方法。地图应已按重力对齐，算法求 XY、Z 平移和偏航，不做缩放。地面倾斜、局部重影或搭建偏差过大时先查原图。

### 4.1 首选菜单 5，两点拟合加独立检查

下表两种基准都可用于菜单 5。第一次只有地面路线时优先用同名停车位。所有检查点都要独立实测，不能用本轮拟合结果回填。

| 基准 | 需要提前准备的内容 | 选中后怎么输入 |
|---|---|---|
| 停车位 | 已打点且有独立实测 field 坐标。用 9 录入启动先验，11 录入同名坡前或其他已知目标 | 选择同名停车位，自动读取回环修正后的 map 坐标。仅由本图导入的节点不能反过来充当独立基准 |
| 固定几何 | C 执行 `pcl_viewer maps/school/map.pcd`。可尝试 Shift + 鼠标左键拾取，确认终端确实返回 XYZ。优先用两条边拟合出的交点，当前菜单不自动提取角点 | 选 [catalog.yaml](field/catalog.yaml) 中的特征，输入同一点的 `map X Y Z`。选“自定义基准”则先输 field XYZ，再输 map XYZ |

1. 选 **5**。可选已实测的 `blue_ground1` 和 `G_ramp_in` 拟合，另选独立可见固定特征检查。若使用 L2，依次选 `L2_NW`、`L2_SE`、`L2_NE`。三者理论坐标依次为 (−1.5, 1.5, 0.9)、(1.5, −1.5, 0.9)、(1.5, 1.5, 0.9) m。输入框里填 PCD 中的实测值，不能照抄理论值。
2. 选两个尽量远的点，map 和 field 内的水平基线均至少 1 m。第三点不共线，与拟合点水平距离至少 5 cm。角点统一取平台上表面。若使用中央基座，取顶部中心轴，不能用圆柱侧面。先用现场北向和红蓝侧区分对称角点。
3. 提示“再加一个检查点”时输入 `y` 可继续，加一个远离拟合区的固定点更容易发现地图形变。按回车结束。
4. 看 `field_from_map`、拟合最大误差、检查最大误差。两种误差都必须小于等于 `MAX_ERROR`，默认 0.03 m。核对坐标轴和角点身份后输入 `SAVE`。若拒绝，检查单位、点名、角点高度、基线和地图质量，重新选 5。

**通过条件**为出现 `alignment.yaml` 和 `points.csv`，有目标时还应看到“已推算”及数量。若标定通过但生成候选失败，先检查同名模板冲突，再用 6 重新计算。三点误差小只能验证这些对应点，不能排除整组角点错转了 90°。

### 4.2 备选菜单 12，一个完整位姿加远点检查

适用于工装固定了朝向的水平停车位。选 **12** → 选择既有实测记录又有已知 field 位姿的同名停车点 → 选距该点水平至少 1 m 的独立几何特征 → 输入该特征在 map 的 XYZ → 检查残差后输入 `SAVE`。本方法使用停车位朝向，人工摆放角度不可靠时用 5。

**通过条件**为 `alignment.yaml` 含 `anchor`、`check_ref` 和合格的 `check_max_m`。菜单 12 不生成新的 points.csv。两种方法都把标定与 map.pcd 的 SHA-256 绑定。

### 4.3 检查换算和候选点

按 0 退出菜单后可在终端 C 查看当前结果。若没有候选目标，检查已保存的停车位并选 6，再运行检查。换场时手工替换下方目录。

```bash
python3 - <<'PY'
from pathlib import Path
import hashlib, json, yaml
folder = Path('maps/school')
a = yaml.safe_load((folder/'alignment.yaml').read_text())
with (folder/'map.pcd').open('rb') as f:
    assert hashlib.file_digest(f,'sha256').hexdigest() == a['map_sha256'], '地图指纹不匹配'
print('field_from_map', a['field_from_map'], '检查最大误差(m)', a['check_max_m'])
c = json.loads((folder/'candidates.json').read_text())
assert c['map_sha256'] == a['map_sha256'], '候选与地图不符'
for name, item in c['targets'].items():
    print(name, item['source'], item['field']['position'], item.get('measured_field',{}).get('position'))
PY
```

确认停车位落在实际区域，车头方向正确。6 仅换算坐标。若存在旧图或理论同名点，检查 measured_field 一列。7 导入时只选择当前地图中实测的任务名（含可选 13 号），优先使用实测结果。

### 4.4 搭塔停车位

使用 `field_from_map × map_from_base`，保留实测底盘位姿。导入记录含 recorded_base=true 和 transit=stop，不附加 operation 或夹爪偏移。旧图维护的 13 是独立夹爪模板，14 仅维护旧节点通行属性；本流程无需使用，不能将实测停车位再当成塔中心。

<a id="graph"></a>
## 5. 导入节点，建立一条可测试路线

进入 `./run.sh field-menu`。没有自动补途经点或跨层连边的功能。

1. 选 **7 导入实测停车位**，按名称选择 blue_ground1，核对后输入 ADD。再导入 G_ramp_in。更新旧节点需输入 UPDATE，会移除其原有连接，需要重新实测。
2. 选 **8 核验连边**，选择 blue_ground1 和 G_ramp_in，仅当实测可双向直达、无障碍且转身净空足够才输入 VERIFIED。不能直达时保留为未连通。

3. 按 0 退出，执行下列检查。已有数据的改写会保留备份。节点和边由各场地共用，编辑后重新启动导航。

```bash
python3 -m json.tool field/topology_map.json
cat field/start_poses.yaml
```

**通过条件**为 `nodes` 中有预期目标且姿态正确，`edges` 中起终点名称正确、代价为正、所有边均为 `verified: true`，从启动处确有路线通往 G_ramp_in。菜单拒绝水平距离小于 1 cm 或高度差大于 12 cm 的连边。孤立节点可能出现在目标菜单里，但从其他节点无法到达。

还可以用下方命令在启动前检查首测路线。这里从已知启动点模拟查询，不发目标、不启动车辆。L1 示例把 python3 命令中的两个名称改成 `blue_l1` 和 `L1_private_N`。

```bash
source env.sh
python3 - blue_ground1 G_ramp_in <<'PYROUTE'
import sys, yaml
from pathlib import Path
from geometry_msgs.msg import PoseStamped
from multi_robot_navigation.topology.topology_graph_data import TopologyGraphData
from multi_robot_navigation.topology.topology_planner import TopologyPlanner
start, goal = sys.argv[1:]
x, y, z = yaml.safe_load(Path('field/start_poses.yaml').read_text())[start][:3]
pose = PoseStamped()
pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = map(float, (x,y,z))
graph = TopologyGraphData(str(Path('field/topology_map.json').resolve()), read_only=True)
path, names = TopologyPlanner(graph, 'field').plan(goal, pose)
if not names:
    raise SystemExit('无可用路径，请查同层节点、入口距离和连边')
print(' → '.join([start] + names))
PYROUTE
```

检查路径包含目标 G_ramp_in。本节手动拓扑只支持已核验的同层连边，不能将坡道或爬楼动作画成普通边。所有固定任务点均为停车节点。

<a id="area"></a>
### 5.2 启用实测边界与同层绕行

**刚下载时没有现场实测文件。** 默认可以沿人工验证的拓扑边做速度预览和点云保护，但不允许临时离开路线绕行。先运行以下离线检查，不连接电机或传感器。

```bash
cd ~/up_ws
./run.sh bypass-test
./run.sh cloud-bench
./run.sh area
```

1. 前两项分别查看绕行测试 PASS 和分阶段处理时间。第三项读取 `settings.local.sh` 的场地与队色。以下以 `school`、`blue` 为例。第一次会生成 `field/areas/school_blue.draft.yaml`，重复执行不会覆盖原测量值。
2. 停止导航后执行 `nano field/areas/school_blue.draft.yaml`。保留真实搭建且已测量的楼层，整段删掉没有核验的楼层。把每个 `bounds` 下的四个 null 替换为 field 中的实际支撑面范围，顺序为最小 X、最小 Y、最大 X、最大 Y，单位米。每块缺失地板、孔洞或其他禁行矩形都在 `exclude` 列表追加同顺序四个数。矩形覆盖不了的复杂边缘按保守范围扣除。文件与[完整场地模板](field/arena_v4.yaml)取交集。学校只有半场，切勿直接套完整场地外框。
3. 执行 `nano field/robot.yaml`。测量 `base_link` 至前、后、左、右最外沿的四个正距离，计入夹爪和物品，在 `footprints` 下分别写入 empty、earth、sky。空载初值每侧 0.35 m，另外两种未实测为 null。操作距离与防碰撞外廓分别填写。带载配置不启用地面层。可在 `self_masks` 按载荷添加确认为自身的回波盒，顺序为最小 XYZ、最大 XYZ，单位米。不要屏蔽整片抓取空间。
4. 独立核对 field 的轴向、队色、层高、起点和禁区后，才将草稿的 `verified` 改成 true。确认没有同名正式文件后执行以下操作。切换红方、调试场或正式场时以菜单输出的文件名为准，单独测量。活跃文件无效会阻止启动，不能靠删除文件放行未验证路线。

```bash
mv -n field/areas/school_blue.draft.yaml field/areas/school_blue.yaml
./run.sh area
```

**通过条件**为输出实际文件、生效楼层和对应载荷外廓。重新启动 `./run.sh nav` 后才会生效。测量文件只保存在本机，不随 Git 上传。临时绕行不会跨层，当前未接入公共区优先权识别，对 L1 公共建塔区及 L2 塔区保守封闭。

<a id="nav"></a>
## 6. 从启动位姿到指定目标

### 6.1 放车、选源、查位姿

停止全部旧建图或定位进程。将车按第 1 步标记摆回启动位，核对朝向，保持静止。A 执行以下命令并保持运行。

```bash
./run.sh nav
```

B 执行 `./run.sh status`。看到选源结果后用 Ctrl+C 退出观察，保留 A。

| 状态 | 含义和下一步 |
|---|---|
| waiting | 等至少 3 帧新鲜里程计，跨度至少 0.15 秒。长时间等待先查第 2 步的话题和时间戳 |
| localization | 已接受两次 ICP 并通过启动位姿检查。用独立地标检查是否对到了正确半场 |
| slam | 当前使用固定起点和在线 PGO。若本轮要测重定位，记录回退原因，不能将其计作重定位成功 |
| blocked | 初始化移动超过 5 cm 或 4°、跟踪失效等。查 A 的具体日志，重新摆车启动 |

C 执行以下命令逐条检查。定位 TF 链为 `field → map → odom → body → base_link`，body 是 IMU。

```bash
source env.sh
ros2 run tf2_ros tf2_echo field base_link
ros2 topic echo /br/planner_ready --once
ros2 topic echo /br/controller_ready --once
```

**通过条件**为位姿持续更新，XY、支撑面高度、车头方向符合现场，两项就绪均显示 `data: true`。在在线 SLAM 模式下，起点读数来自输入先验。遥控短距离移动至已知地标再返回，核对位移、方向和高度，避免仅凭起点吻合判断成功。规划要求车辆距同层节点或已验证线段不超过 12 cm。

### 6.2 先监听，再发目标

C 观察速度。另开终端 D，先进入工作空间并监听本次任务完成话题，避免错过一次性消息。

```bash
# C
source env.sh
ros2 topic echo /br/preview/cmd_vel
```

```bash
# D
cd ~/up_ws
source env.sh
ros2 topic echo /navigation_complete
```

B 执行 `./run.sh goal`（主菜单 6）。从动态列表选择 **G_ramp_in**，L1 示例选择 **L1_private_N**。目标菜单的 1 是取消导航。程序最多等 6 秒确认规划和控制均就绪，然后向 `/nav_goal_name` 发送一次。若提示“未发目标”，先排查就绪状态。

| 现场观察 | 怎样判断通过 |
|---|---|
| A 收到任务 | 看到目标名称、规划路径和“发送段”。目标命令退出只代表发令过程结束 |
| 路径 | 需要核对整条路线时，在发目标前另开已加载环境的终端运行 `ros2 topic echo /global_plan --once`。路径坐标系应为 field，本例直达坡前，终点 G_ramp_in 只出现一次（同点修正除外） |
| 控制 | A 出现 OMNI LOS、OMNI FINE，短段可直接进入 FINE。C 的 linear.x、linear.y 单位 m/s，angular.z 单位 rad/s，正方向为前、左、逆时针。检查速度方向和停车趋势 |
| 同层跟随 | 遥控手按已核实的路段低速移动车辆，观察 A 是否按顺序切段。原地不动超过 10 秒可能锁停。速度输出仅供对照 |
| 到点 | A 显示“导航完成”及本次目标名，D 收到对应的 `data: G_ramp_in` 或 `data: L1_private_N`，C 最后收到零速度。独立量测底盘实际停车误差和航向，区分软件完成与真实精度 |

### 6.3 全向与夹爪验收

BR 启动脚本已启用全向控制。沿每段直线做 LOS 横向纠偏，按实际进度从当前车头角沿最短角插值到下一节点 yaw，再按实时车头角把速度转到车体系。同一段可覆盖多个拓扑点，段末停车。

用 `./run.sh goal` 逐次选择已核验的目标，先在空旷同层检查。

| 测试条件 | 预览通过条件 |
|---|---|
| 车头沿 field +X，目标在正左，终点 yaw 不变 | 以正 vy 为主，无需先左转 90°。同姿态目标在正后时 vx 为负 |
| 前方长直段，目标 yaw 改变 90° | 遥控车沿路段推进，途中出现平移和角速度同时非零，车头变化时 vx、vy 随之变化 |
| 选择 4～11 的实测停车位 | 应显示 `tool=base`。仅独立旧图夹爪模板显示 `tool=sky` 或 `tool=earth`。实测点仅追踪底盘位姿，不使用夹爪力臂补偿 |
| 终点保持 | 默认连续 5 个不同 TF 时间戳，底盘水平误差（旧图夹爪模板另查工具误差）≤ 0.015 m，航向误差 ≤ 1°，支撑面高度误差 ≤ 0.10 m，预览线速度 ≤ 0.025 m/s、角速度 ≤ 0.03 rad/s，LIO 速度有效时还要满足平移 ≤ 0.05 m/s、转速 ≤ 0.06 rad/s，预览收至零后才确认到位。观察 `stable=5/5` 和最终任务名 |

实测停车位的 `tool_xy` 与底盘平面误差相同，不代表夹爪真实误差。用卷尺独立复测操作中心，分别记录前后偏差。这些阈值不代表实车精度。尚未接入 D435 视觉闭环、实车轮速反馈或夹爪动作，导航完成不代表抓取成功。

**取消**时在 B 再执行 `./run.sh goal` → 1，检查 A 的取消或停止日志和 C 的零速度。遥控手独立停车，勿依赖预览指令制动。结束测试先停稳车辆，再按 Ctrl+C 关闭 A 和其他观察终端。

### 6.4 运动日志与障碍测试

启动导航后在 A 查找“运动日志”路径。另开终端执行以下命令，控制期间约每 0.5 秒写盘一次。

```bash
cd ~/up_ws
tail -f "$(ls -t log/motion/motion-*.csv | head -1)"
```

| 字段 | 如何检查 |
|---|---|
| segment、leg、state、tool | 同一段经过 B 时 segment 不变、leg 增加。检查 TRACK、WAIT、LOCK、PAUSE、CANCEL、ARRIVED，终点的 tool 应与目标吻合 |
| field_x、field_y、yaw、goal_* | field 下的底盘与段末位姿。remaining、cross_track 是当前直线的纵向剩余和横向修正量，单位米。lookahead 为前瞻距离，FINE 时为 0 |
| cmd_*、lio_*、sim_* | 依次为预览指令、连续 odom 底盘运动估计、旁听模式模拟轮速反解。均为车体系 m/s、rad/s。空白表示无有效样本。sim 不进入控制 |
| ros_ns、pose_ns、odom_ns、scan_ns、wheel_ns | 分别为记录、field 位姿、里程计、点云、模拟轮速回传时间，单位 ns。odom 数据超过 250 ms 会退回指令估计，检查 TF 来源。field 和点云仍执行原超时锁停 |
| memory_hits、dropped | 记忆点数及日志累计丢行数。dropped 应为 0。日志队列满时保留控制节拍，日志只存本机 |

1. 先在无障碍同层路段对照 stop 和 auto。用 `./run.sh goal` 发同一个目标，记录同一路线时间和 B 前后的速度。自适应前瞻默认 0.24～0.65 m，速度上升时增大，偏离路线或接近弯道时缩短。
2. 用离线 `./verify.sh` 检查障碍掉帧和方向。当前点云立即参与判断，历史点默认在 odom 保留最多 0.40 s、最多 10 帧。障碍离开后可能要等记忆到期及 3 帧清空。新鲜点云和定位仍是继续运行的前提。
3. 检查 35～40 cm 边界余量时，以方形车体半宽为准。仅在无旋转、所有近点净空严格增加、整条预测轨迹通过检查时允许沿指令低速退出，最高 0.10 m/s。车身命中、向障碍接近、擦边、旋转或退出侧另有障碍不能放行。仅启用实测区域时才生成绕行路线。
4. 参数在 [nav_config.yaml](src/multi_robot_navigation/config/nav_config.yaml)。空载预览平移 jerk 上限 2.7 m/s³，角 jerk 上限 20 rad/s³，按标称 50 ms 周期计算。急停、取消和碰撞限速优先，实际车体响应需复测。用 `./run.sh compare` 检查基线变化，查看 `log/motion-comparison.csv`。命令需完整 Git 历史。

<a id="local"></a>
### 6.5 稠密导航点云、深度融合与局部地图验收

启动导航后，在另一个终端逐条运行。观察频率的命令用 Ctrl+C 结束。先看传感器和分类，再发目标。独立建图时没有默认的分类节点。

```bash
cd ~/up_ws
source env.sh
ros2 topic hz /fastlio2/navigation_cloud
ros2 topic echo /br/perception/status --once
ros2 topic hz /br/nav_cloud
ros2 topic echo /br/local_status
```

- 在 RViz 将 Fixed Frame 设为 `field`。添加 PointCloud2 `/br/nav_cloud` 并按 intensity 上色，0 是支撑地面，1 是实体，2 是低于支撑面的实际回波。室内开阔平地应观察到 `fit=True`、`floor>0`。放一块安全测试障碍物，检查 `solid` 与空间位置。拟合失败时该帧不新增支撑地面。无回波不能证明有地面。
- D435 先用 `CAMERA=true` 检查设备。测得 `base_link ← 深度光学坐标系` 后才填写 `base_from_depth_optical` 的 XYZ 和 roll、pitch、yaw，单位米和弧度。光学系右、下、前。保持 null 时只采集。重启后用 `ros2 topic list | grep points` 及 `ros2 topic echo /camera/camera/depth/color/points --field header --once` 核对 `depth_points_topic` 和 `depth_optical_frame`，观察 `depth>0`，核对两路点在同一实物表面是否重合。时间差大于 80 ms 或变换不可用会跳过深度帧，雷达断流不能由相机顶替。
- 已配置实测边界并发出目标后，在 RViz 添加 Map `/br/local_costmap`、Path `/br/local_plan`、PointCloud2 `/br/predicted_obstacles`。代价地图值 −1 表示未知，100 表示不可绕入，预测点不代表已确认的机器人身份。正常直行时局部路径可以为空。
- 另开终端执行 `source env.sh`、`ros2 topic echo /br/navigation_result`。观察 `DIRECT` → `BYPASS` → `KEEP`、日志中的 `REJOIN` 以及原任务 `ARRIVED`。持续受阻可能出现 `REPLAN`，临时排除原边并等停车确认后最多重算一次。无解时 `BLOCKED`，定位或车身保护触发时 `LOCKED`，检查日志和现场后重新发目标。临时绕行点不能产生任务完成信号。
- 本机复核可运行 `./run.sh bypass-test`。第一项应只报告一次原目标到达，第二项应看到移动障碍横穿后恢复、无地面证据时改走已核验备用路线、取消不误报到达。详见[参数和失效条件](docs/local_navigation.md)。

<a id="retry"></a>
## 7. 换场、重试与对照测试

更改参数用 `nano settings.local.sh`。每次先停稳、结束旧任务和进程，重新运行菜单核对首行。仅修改文件不会改变已运行的节点。

| 场景 | 操作 | 预期结果 |
|---|---|---|
| 只验已有地图 | 有已标定的 PCD 和实测启动位时执行 `./run.sh loc`，另开终端执行 `./run.sh status` | 应为 localization。缺文件可能在启动时直接报错，匹配失败不回退，不启动控制器。退出 loc 后才能启动 nav |
| 无赛前图 | 设 `MODE=slam`，从固定位置运行 `./run.sh nav`，按第 6 步选目标 | status 显示 slam。无需 PCD，但必须有正确启动位姿及已验证同层路线 |
| 调试场有图 | 设 `SITE=test`、`MODE=auto`，运行 `./run.sh nav` | 检查是否为 localization，并实测地标。地图文件指纹不能证明两个实体赛场相同 |
| 正式场能扫图 | 设 `SITE=match`，按第 2～4 步保存并标定，选 6 检查已知目标，再核验第 5 步的关键路段 | `maps/match` 中的地图、标定和候选一致。一般不必重打全部 field 目标 |
| 自动回退 | 保持 `MODE=auto`，运行 `./run.sh nav` | 地图缺失、指纹不符、地图加载或 ICP 失败、超时时，检查 A 中原因及 status 的 slam。LIO 无有效数据时不得发车 |
| 搬车重试 | 先取消并停稳，关闭 A。改 `TEAM` 和 `START`，核实对应键及同层图。放车静止，重新执行第 6 步 | 重新选源且两项就绪均为 true，核对实际位置后重新发目标。行驶中丢定位不会自动把当前位置设为启动点 |

若采用手持建图，用固定几何特征标定。手持时的 base_link 由车载外参推算，不能直接当停车目标。装回 BR 后从真实启动位验证重定位与定位连续性。

### 建议的首轮验收记录

用同一条路线、同一启动标记分别跑 auto 和 slam。记录实际选源、回环数、初始化耗时、坡前停车位的独立平面误差与航向误差、返回启动位的偏差、锁停次数与原因。每次失败也记录。闭合距离只描述起终点一致性，不能代表全程精度。

<a id="trouble"></a>
## 8. 故障与锁停排查

| 现象 | 处理及恢复判据 |
|---|---|
| 车载打点无确认 | 检查 A 的 PGO 进程、`ros2 service list` 中的 `/pgo/waypoint` 和第 2 步里程计。按 L 查重，静止约一秒后再记录 |
| 保存提示 `Refusing to overwrite` | 当前目录非空。不要退出 A，先确认并归档已有整套文件，再在空目录重试。不要删除未保存的工作 |
| 标定无可选停车位 | 检查 `waypoints.yaml` 点名能否和启动位、模板或拓扑节点逐字匹配。手持地图改选固定几何 |
| 目标不可选、空路径或无位姿 | 查第 5 步的 ADD、VERIFIED、同层、连通性及 12 cm 接入范围。核对第 6 步两项就绪，改图后重启 |
| 短暂占道 | 先输出零速度，回原路需连续 3 个不同时间戳的点云确认清空。若启用局部规划，可选择独立安全的新轨迹。人工暂停不会自动解除 |
| 持续占道或车身命中 | 原边持续无解 2 秒可请求一次拓扑换路，保护等待超时或车身命中时锁停。查 base_link 下最近命中点 XY、侧边、距中心距离、框内点数和点云年龄。正方形车身按半边长判断，自身结构也可能被扫到 |
| TF 或点云过期 | 看 `[锁停]` 的数据年龄，允许 −50～350 ms。用下方命令逐段查，map → odom 为全局修正，odom → body 为前端。若两者均旧，回查雷达和 IMU。静态 TF 只需确认存在且外参正确 |
| 位姿突变 | 比较参考与当前 XYZ、Yaw 和时间间隔。水平位移超过 0.35 m、高差超过 0.18 m 或最短航向差超过 20° 时锁停。参考位姿取自运动进展检查，可能早于上一帧 |
| 10 秒无明显运动 | 查看遥控手是否实际移车，核对 TF 是否跟着更新。上位机不会自行驱动车辆 |

```bash
source env.sh
ros2 run tf2_ros tf2_echo map odom
ros2 run tf2_ros tf2_echo odom body
ros2 topic hz /fastlio2/body_cloud
```

导航终端 A 每次锁停先发零速度，再打印一次 `[锁停]`，包含路径段标识、模式和最近有效 field 位姿。逐段 TF 年龄为再次查询时的快照。确认清障、位姿和时间戳正常后重新发目标。若状态为 blocked，按第 7 步重新初始化。详细限制见[工程说明](docs/engineering.md)。

<a id="vision"></a>
## 9. 天空方块视觉 · game_1 YOLO

采用 yolorf_ws 的 C++ game_1 路径，保留最新完整 RGB-D 帧采集、YOLO11 实例分割、点云平面与立方体表面配准、跟踪和静止检查。仅支持 YOLO 模式。独立 CMake 工程用 COLCON_IGNORE 隔离，导航构建不依赖 ONNX Runtime。

### 9.1 环境和无相机验收

需 CMake 3.18+、C++17、OpenCV 4（含 DNN 和 highgui）、librealsense2 开发文件、yaml-cpp、nlohmann-json、ONNX Runtime CPU C++ SDK 以及 Python OpenCV、NumPy、SciPy、rclpy 和 std_msgs。本机 SDK 位于 `~/.cache/yolorf/onnxruntime-1.23.2`。其他机器请在首次配置前执行 `export ONNXRUNTIME_ROOT=/实际路径/onnxruntime`，目录下需有 include 和 lib。更换 SDK 时按需清理 build/vision 的 CMake 缓存再配置。Python 的 onnxruntime 包不能替代 C++ 头文件。

```bash
cd ~/up_ws
./run.sh vision-model
./run.sh vision-build
./run.sh vision-test
```

- 第 23 项检查 [yolo11n_seg_train2_last.onnx](vision/game_1/models/yolo11n_seg_train2_last.onnx)，预期 SHA256 为 `900adc83782c71a6659d27534d26bd35bad70741ae2620538cc29defb4a48fe8`。缺失时可执行 `./run.sh vision-import /路径/同版.onnx`，脚本不会覆盖已有文件。部署无需原始 yolorf_ws。
- 第 24 项生成 build/vision/game_1_pose。第 25 项应通过三项 CTest、ONNX 空深度拒绝和 ROS 消息回读。合成几何测试使用已知掩码。另执行 `./run.sh vision-test 录制目录` 可验证正样本实际 YOLO 检测和三维位置，需要目标清晰、深度可用。
- 有原版和录制数据时可运行 `source env.sh && python3 vision/compare.py ~/yolorf_ws/game_1`。按目录名排序均匀抽取最多 24 帧，逐帧比较实例数和全部位姿字段，保留无解帧。这个对照不验证连续跟踪、帧率或绝对精度。

### 9.2 D435 实时显示与回放

1. 先关掉 RealSense Viewer、其他相机程序和占用设备的 ROS 节点。settings.local.sh 保持 `CAMERA=false`。这里由 game_1 直接打开设备，不能与第 6.5 节的 ROS 深度流同时使用同一台 D435。
2. 在有桌面的终端运行 `./run.sh vision`。彩色和深度均为 640×480，目标 30 Hz，实际处理速度依赖 CPU。放入红蓝天空方块，检查画面、轮廓、中心和坐标轴。按 1、2 切换显示，S 保存，Q 或 Esc 退出。保存目录 vision/game_1/outputs/diagnostic_* 已忽略。
3. 退出实时程序，运行 `./run.sh vision-replay`，按提示输入保存的目录。也可在命令后直接写路径。目录需含 rgb.png、result.json 和匹配的对齐深度。默认重新运行 YOLO，不使用保存的掩码。空 poses 表示当前帧无可用几何解，不能沿用旧目标。

### 9.3 ROS 2 观测接口

终端 A 运行 `./run.sh vision-ros`。终端 B 执行以下命令。终端 A 用 Ctrl+C 停止。

```bash
cd ~/up_ws
source env.sh
ros2 topic hz /br/vision/game1
ros2 topic echo /br/vision/game1 --once
```

第一条观察频率后按 Ctrl+C，再看单条。消息为 std_msgs/String，内容是每帧 JSON，队列深度 1。frame_id 为帧编号，frame 为 color_optical。sensor_times 保留原时钟域，host_rx_unix_ms 为主机接收时刻，不能直接充当曝光时刻或 field 的 TF 查询时刻。

- instances 为分割数量。poses 中 translation_vector_m 按光学系右、下、前排列，单位米。center_y_up_m 仅用于显示。检查 mask_source、segmentation_reused、depth_rmse_m 和 orientation_valid。只有方向有效才读取 transform_matrix。
- [方块模型](vision/game_1/config/object.yaml) 边长 0.20 m，红色半区沿物体 +Z。绕该轴存在 90° 等价姿态，连续跟踪不保证唯一朝向。使用实际方块核验尺寸、颜色和深度比例。
- 节点只发布观测，不发 TF、底盘或夹爪命令。按[第 10 节](#calibration)标定彩色光学系到 base_link 的外参。自动对准前还需统一时钟、选择目标并验收丢帧停靠。不能把深度光学系外参直接套到彩色系。

<a id="calibration"></a>
## 10. D435 彩色相机到底盘外参

**目标**　求唯一固定的 `base_from_color_optical`，把 game_1 的相机观测转到当前车身。无需雷达地图或 field 定位。保持底盘无动力、车轮支撑状态与比赛一致，固定相机支架。标定期间不要执行串口驱动或机构动作。

### 10.1 打印和准备

1. 下载 [A4 横向矢量标定板](vision/BR-Charuco-A4.pdf)。用 A4、横向、实际尺寸 100% 打印一页，关闭适合纸张、无边距放大、页眉页脚。不要打印网页或截图。贴在不反光的平整硬板上，避免鼓包，保留白边。
2. 本版固定 7 列 × 5 行，DICT_5X5_100，ID 0～16，方格 35 mm，标记 24.5 mm，24 个内角点。用钢尺测下方 100 mm 刻度线和图案外框 245 × 175 mm，建议三项各差不超过 0.5 mm。超限或横纵缩放不一致就重印。不要以纸张外角做基准。
3. 在第 9 节环境基础上需要 Python OpenCV **含 aruco**、pyrealsense2、NumPy、SciPy。PDF 自动测试需要 poppler-utils 的 pdftoppm，重新生成 PDF 才需要 reportlab。使用与 run.sh 相同的系统 Python，本机验证 OpenCV 4.6。先运行下列命令，不需要给底盘上电。

```bash
cd ~/up_ws
source env.sh
python3 -c "import cv2, pyrealsense2, scipy; print(cv2.__version__,cv2.aruco.DICT_5X5_100)"
./run.sh vision-build
./run.sh vision-test
```

应看到 3 项 CTest、标定 pytest、ONNX 和 ROS 回读通过。旧版二进制缺少序列号和内参标识，更新后必须重编。只连接一台 D435 或 D435i，关掉 Viewer 和所有占用设备的程序，设置 `CAMERA=false`。标定读取设备实际 640×480 彩色内参，与游戏视觉使用相同配置。非零特殊逆畸变等不受支持时停止，不能把畸变手动清零。

### 10.2 先建立机械测量基准

`base_link` 原点取底盘设计中心在支撑平面的垂直投影。X 正向车头，Y 正向车左，Z 向上。用前后轮轴中心线及左右轮中心线定位原点，和机械图纸复核。用直角尺、铝型材或带定位孔的工装把基准延伸到车前。全部坐标从同一底盘原点量，支撑面为 Z=0。若夹爪移动会带动相机，固定外参只在同一机械状态有效。

面对印刷面、顶部文字正向阅读时，测量以下三个**图案外角**。编号随板旋转，不能按相机画面重新排序。TL、TR、BL 是棋盘边界的交点，均不在白纸边缘。

```text
TL ──────────── 245 mm ─────────── TR
│            7 × 5                 │
175 mm      黑白有效图案             │
│                                  │
BL ────────────────────────────────┘
```

例如一块竖直板正面朝车，图案中心位于车前 900 mm、左偏 0 mm、高 250 mm。站在车上往前看，板的左侧为车左。此时 TL=(900,122.5,337.5)，TR=(900,-122.5,337.5)，BL=(900,122.5,162.5)。斜放时逐点量三维坐标，避免沿用竖直板数值。**这是几何示例，请依据真实板位测量。** 只有相机拍到的板，没有任何底盘基准测量，无法解出本任务的安装外参。

### 10.3 采集和填表

```bash
cd ~/up_ws
./run.sh calib-capture
```

- 菜单 29，窗口显示检测内角点和数量。等曝光稳定，板静止、图案清晰、无反光。每个位置只按一次小写 `f` 保存拟合样本，另选从未用于拟合的位置按 `v` 保存独立检查样本。少于 12 个角点不会保存。以终端打印的文件名为准，`q` 或 Esc 退出。
- 最少 6 个 f 和 3 个 v，建议 12～18 个 f、5～8 个 v。覆盖实际预抓取距离与近端工作区，左右、近远和高低都变化，包含倾斜板位。中心间距大于 20 mm。避免所有点同高共面。拟合内角点投影至少跨 180 × 120 px，三维点最薄方向标准差须大于 15 mm。视野不足时调整工装，不能用重复帧凑数量。
- 每次采集生成 `calibration/日期-时间/`，该目录不随 Git 发布。保存原图、`samples.json` 和 `survey.csv`。每保存一张就记录板角坐标及文件名，退出后再编辑 CSV。保留表头、文件名和采集分组。每行按 TL、TR、BL 顺序填九个毫米数值，UTF-8、英文逗号、小数点。不要改 samples.json 中的角点和相机信息。

```csv
image,TL_x_mm,TL_y_mm,TL_z_mm,TR_x_mm,TR_y_mm,TR_z_mm,BL_x_mm,BL_y_mm,BL_z_mm
01-fit.png,900,122.5,337.5,900,-122.5,337.5,900,122.5,162.5
```

### 10.4 求解和判读

```bash
./run.sh calib-solve
```

菜单 30 提示输入本批次目录，例如 `calibration/20270101-120000`。也可把目录作为第二个参数。程序检查尺寸、直角、方向、分组和退化，用拟合板位的底盘系角点求 PnP，再用 soft-L1 重投影损失联合精修，最后求逆得到 4×4 的 **base_link ← color_optical**，平移单位米。检查板位单独用板局部角点求 PnP，再把板中心转到底盘系与工装测量值比较，不参与优化。

| 输出 | 验收条件及含义 |
|---|---|
| 每张 rms_px | 全部 ≤1.0 px，含独立检查位。建议争取 ≤0.5 px |
| delta_mm | 检查位预测中心减实测中心，顺序 X、Y、Z，保留正负 |
| xy_mm 与垂向 | 每个独立位 XY 欧氏距离 ≤10 mm，绝对 Z 误差 ≤10 mm |
| passed | 所有条件同时满足才能启用，终端打印 PASS，保留 result.json |

尺寸检查允许长宽各偏差 2 mm，直角归一化点积上限 0.015。超限先检查单位和角点顺序。整组同向偏移先核对底盘原点，近处合格远处变差先查俯角、打印尺度及内参。单板残差大就对照原图检查该位的记录和板面平整度。不要删除失败板位来过门限。发生误填时保留旧批次，复制图像、samples.json、survey.csv 到新的空目录，修正后复算。已有 result.json 不会被覆盖。

通过后还应对照 CAD 检查矩阵前三行第 4 列是否接近彩色镜头光心的安装 XYZ，第三列为光轴在底盘系中的方向，车头下视时一般 X 正、Z 负。所有板位共用同一个错误机械基准时，重投影仍可能很好。请另用独立量具验证实际方块。

### 10.5 显式启用与坐标核对

在 settings.local.sh 新增一行，替换成实际批次。保留其他设置。清空该变量并重启即可恢复只发原始观测。不要把矩阵填进导航点云的 base_from_depth_optical。

```bash
BR_COLOR_CALIB=calibration/20270101-120000/result.json
```

终端 A 运行 `./run.sh vision-ros`。终端 B 查看两个同帧输出。

```bash
cd ~/up_ws
source env.sh
ros2 topic echo /br/vision/game1 --once
ros2 topic echo /br/vision/game1_base --once
```

上述两次 echo 只用于检查接口，精确比较请按 frame_id 配对或对同一保存帧运行菜单 28 和 31。底盘话题仍为 std_msgs/String JSON。原始输出增加 camera_serial 和 color_profile。未配置时不发底盘话题，未通过、设备序列号不符或内参不匹配时拒绝转换。镜头或支架变动即使序列号不变也必须重标。

- 点用 `p_B = R_BC p_C + t_BC`，完整姿态用 `T_BO = T_BC × T_CO`。输出 frame=base_link，translation_vector_m 按前、左、上排列。有效方向附 transform_matrix 与 quaternion_xyzw。方向无效时只保留中心及质量信息。保留帧号、采集时间信息和 source_index，后者仅代表本帧数组下标。
- 朝车左移动方块，底盘 Y 应增大。向车前远离底盘时 X 应增大，抬高时 Z 应增大。校验光轴方向、米与毫米换算。空 poses 不继承旧目标。没有发布固定方块 TF，也没有补偿车体运动或消除绕红蓝轴的 90° 等价性。
- 菜单 26 按 S 保存新样本并退出。分别运行 `./run.sh vision-replay` 和 `./run.sh vision-base`，输入同一 diagnostic_* 目录。旧样本缺少可核对的相机序列号，只允许原始回放，不手工伪造序列号。拍摄时必须保持相同安装位置。

### 10.6 用天空方块独立验收

1. 固定底盘和方块，画面内只留一个目标。用定位槽或独立尺具确定方块中心在底盘系的 XYZ。若实物边长 200 mm 且水平放在与底盘同一支撑面，中心高为 100 mm；有台座就加台座高度。注意抓取中心和底盘原点不同。
2. 保持终端 A 的菜单 27 运行，终端 B 执行 `./run.sh calib-check`（32），按提示输入毫米坐标，例如 `800 0 100`。20 秒内收集 60 个不同帧号，禁止多源发布。取近、中、远各左中右至少九点，覆盖真实夹爪伸出位置。每点换位再放回，至少重复三轮。
3. total 为收到的不同帧数，valid 为恰有一个位姿的帧数。空解和多解计入总数，不混入误差统计。fresh_yolo 单列非复用 YOLO 掩码帧数。bias_mm 为预测减实测的均值，std_mm 为逐轴静止抖动，mean_xy_mm 为平均平面距离，p95_xy_mm 与 p95_abs_z_mm 表示 95 分位平面误差和绝对高度误差。60 帧含相关观测，不能当作 60 次独立摆放。
4. 建议每点有效率 ≥95%、平均平面误差 ≤5 mm、平面和高度 P95 各 ≤10 mm、逐轴标准差 ≤3 mm。fresh_yolo 为零时需重新采样。以上是抓取前的试验目标，工具仅打印统计，最终按夹爪实际容差验收。板位通过而方块偏差大时，另查深度尺度、RGB-D 对齐、遮挡、目标尺寸和分割偏移，不能直接修改安装外参抵消。
5. 姿态另用已知方向的夹具验证。红色面朝上时，输出矩阵第三列应朝上；用量角工装旋转并比较可辨别方向，直立时按 90° 等价方向取最小偏差，方向无效的样本单独计数。此阶段不向底盘或夹爪发命令。

<a id="mechanism"></a>
## 11. W5500、前后夹爪和自身点云（离线验证）

**电控接口以 [UDP 草案](docs/USART2.md) 为准。** 主分支尚未提供 W5500 固件。41～44 不连接物理板，不用菜单 20～22 代替网口。现有正常建图、点位、串口及导航入口保持原行为。首次实车建图保持空载、升降固定和夹爪收拢，不能用模拟参数放行。

### 11.1 先跑无动力测试

```bash
cd ~/up_ws
./run.sh mechanism-test
./verify.sh --all
```

41 使用本机隔离 ROS 域 199，整套回归还使用 196、198，确保无其他发布者。成功应看到机构单元测试、UDP node 和 105 UDP/ROS cycles 三项通过。末尾主动切断反馈，出现“反馈断流”接着打印 PASS 是预期行为。完整回归另检查过滤后的点云进入实际 FAST-LIO2 节点。联调由 PC 模拟 MCU；未测实际 SPI 带宽、板端时钟漂移、刹车和夹持力。

### 11.2 先读电控反馈，再标定实体

使用 [mechanism.yaml](field/mechanism.yaml)，位置米、角度弧度。保留原文件备份。BR3.0.STEP 的伸缩和升降滑车位置不当作回零姿态。以最新固件寻前挡块后的 position_mm 和低位反馈为准，先确认实车烧录版本与配置一致。测量必须在机构可靠支撑、禁止意外动作时进行。不要为量尺寸强迫未核验的组合姿态。

| 测量 | 填入内容 |
|---|---|
| 运输 −201、拾取 −75、前挡块 0 mm | 在同一升降参考高度，分别量腕轴中心相对车架的 XYZ，按顺序填 wrist_at_low 三行。实际无法降至低位时，保持相同姿态，按已标定的升降量折回低位。程序分段插值，不外推 |
| 腕部与翻转 | 沿从动轴测方向，link_reference 依次为图中连杆参考姿态的实际腕角、前夹口间距、后夹口间距。实车复核 flip_cad 和 flip_sign。测带载方块中心相对翻转轴的 sky_center_from_flip，尤其是重力下垂 |
| 后夹爪 | 实测两板中心、对称性、开口和运输姿态。rear_payload_centers 为相对 rear 原点的两个三维偏移，earth_size 为单块尺寸。若为不对称独立气缸、后爪有额外升降或转动，现有对称开口模型不能直接启用 |
| 传感器安装 | 比较底盘四角升高前后雷达、相机离地变化。都相对轮组固定填 fixed，都随车架填 lifted。两个传感器不同步时保持禁用。四角次序为左前、右前、左后、右后 |
| 固定回波 | fixed_boxes 每项为 [中心 XYZ, 实体全尺寸 XYZ]，主车架坐标。padding 为每侧实测残差余量，单位米，最大 0.025。禁止整片屏蔽夹爪工作区 |
| 联锁 | max_skew 为四角最大高差，prepare_seconds 为带载预抬升实测耗时加裕量，transport_vmax、transport_wmax 为预抬升最大平移和角速度，settled_speed、settled_wz 为实测停稳阈值，headroom_required 为需要的地面至上方净高 |

CAD 提供的轮距、轴距、腕轴至翻转轴矢量、左右夹板简化包围盒仅作初始模型。图中后夹板最远约在底盘后方 398 mm，原空载 350 mm 示例可能不够。检查所有运输及伸出姿态的实际碰撞范围，不能因自身点被过滤就缩小安全外廓。重新实测 robot.yaml 的 footprints，现有跨层路线入口仅验收 0.70 m 方形空载模型，尺寸不符时不能套用。

ROS 观测节点只在所有必测值已填、机械组核验后把 calibrated 设为 true。禁止从 tests/integration/w5500_bench.py 抄模拟值当实车标定。实际位姿相对基准不明时保持 false。

### 11.3 数据流与动作许可

- 菜单 42 `./run.sh mechanism-shadow` 订阅 /br/mechanism/feedback（String JSON，stamp 为 ROS 秒，q 顺序见 0x25，换算为米和弧度，另有 load、flags、ack）。输出独立 br_model/base_link 下的车架、前后夹爪、翻转轴、物体与传感器 TF；彩色外参需另配 BR_COLOR_CALIB。/br/mechanism/status 输出实时模型外廓 [前,后,左,右]。这些 TF 不覆盖正式 SLAM 变换，也不自动改变正式规划器的静态外廓。
- /br/mechanism/progress 是需要任务调度提供的 String JSON，含 stamp、velocity 三轴实测速度、eta 剩余秒、flat 水平段、clear 运动及扫掠空间已确认、headroom 净高、arrived 已到点、aligned 塔顶对准。四个许可字段必须为布尔值。真实任务调度尚未自动提供全部许可，不得写死 true。无完整许可不会执行放置。
- /br/mechanism/request_preview 输出 CARRY → PREPARE → READY → PLACE → DONE 或 ABORT。预抬升仅允许天空 Z，保持 −201 mm 回缩和夹持，禁用坡道、爬楼和整车抬升。到点、对准、反馈停稳连续至少 0.2 s 才请求 PLACE。当前固件 Sky_Place_Start 会连带车架升高和松爪，不能直接映射为 PREPARE。断流、接管、故障触发中止，须排查后重新开始一轮。
- 菜单 43 `./run.sh udp-bench` 仅用于配套模拟器。settings.local.sh 填模拟板的 BR_MCU_EPOCH（tick 零对应 Unix 秒），可覆盖两个端口。42、43 与模拟器使用同一独立域。未收到 ACK、速度和许可只请求失能。日常优先用 41 自动创建临时配置和仿真数据。

### 11.4 仅在有同步关节反馈的数据包中测试自身过滤

先用 `ros2 bag info 录制目录` 确认 /livox/lidar、/livox/imu、/br/mechanism/feedback 均有消息。旧包没有机构反馈时不能补造。菜单 35、36 已加入机构话题，有真实发布器才会录到。三个终端先执行 `cd ~/up_ws`、`source env.sh`、`export ROS_DOMAIN_ID=197 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`，不要连接实车或同时运行其他驱动。

```bash
# A 观测器
BR_REPLAY_CLOCK=1 ./run.sh mechanism-shadow
# B 仅 fixed，通过校验后启动独立过滤建图，不开驱动
./run.sh filtered-replay
# C 从实际目录回放，排除旧 TF 和旧里程计
ros2 bag play 录制目录 --clock 100 --topics /livox/lidar /livox/imu /br/mechanism/feedback
```

检查 /br/lidar/self、/br/lidar/filtered、/br/lidar/uncertain（均为 Livox CustomMsg）。按点的 offset_time 分成 5 ms 组，插值关节反馈并检查有向包围盒。切换载荷、帧内反馈间隔超过 45 ms、无反馈覆盖等情况整帧交给 uncertain，不给定位续用过期模型。/br/lidar/lio_input 保留原下标和时间，将自身点 tag 标为 0x30，现有 LIO、独立高度和导航稠密分支均会跳过。遮挡后方仍然未知。禁止以删除后的空白推断可以通行。

44 只用于检查固定传感器下 FAST-LIO2 的输入和输出，不自动保存地图、执行行走或控制夹爪。动态车架模式目前只在 br_model TF 和点云模型中计算，不支持替代正式定位的动态轮组外参。历史回放时注意 ROS 时钟和原系统时间差，不用该入口重新打点。建议检查同一原始帧中邻近真实障碍物是否仍保留、对比空载和带载的位姿漂移及延迟。

<a id="build"></a>
## 附录 A　构建与离线检查

本机已有构建时可直接从第 1 步开始。新电脑需先准备 Ubuntu 24.04、ROS 2 Jazzy、colcon、Livox SDK2、PCL、Eigen、yaml-cpp、Boost、TBB、ROS 消息与驱动依赖、Python NumPy、SciPy、PyYAML、NetworkX、pytest。D435 另需 realsense2_camera，查看点云需 PCL 工具。准备脚本依赖 Git 和已配置 Jazzy 的 APT，将 Sophus、GTSAM 放进 .deps。地图、日志、个人设置、构建产物不随 Git 上传。

```bash
cd ~/up_ws
./prepare.sh
./build.sh
./verify.sh
```

带视觉依赖时运行 `./verify.sh --all`，在导航和串口回归后额外构建视觉、校验权重、执行原生及 ROS 视觉自测。单独运行 `./verify.sh` 不构建视觉。测试用域含 172、173、177 和 192，完整测试结束需看到 wide 重试 PASS 以及视觉 ROS 回读 PASS。

构建汇总应显示 8 个包完成且无失败。离线验证使用本机 ROS 域 162～177、191，确保空闲。检查 pytest 全部通过（含全向闭环仿真、前后操作位、菜单更新和同点切换）、USART2 虚拟串口自测、A→B→C 连续通行与日志、模拟建图、回环打点、局部绕行、移动障碍、6 种定位场景和实测边界启动场景均打印 PASS。断流测试主动触发锁停日志，需结合最终测试结果判断。测试不启动实际传感器或底盘。

### A.1 麦轮联调，无需连接硬件

这两项需要本机的下位机工程 `~/br_ws/BR-main`，以及系统 C 编译器和 ASan/UBSan。工程放在其他目录时，在 settings.local.sh 中设置 `BR_FIRMWARE` 指向含 Test/Mecanum 的目录。无需 ARM 交叉编译器。第 8 项仍可单独测试 Python 协议。

```bash
cd ~/up_ws
./run.sh drive-test
```

使用本机 ROS 域 172，请保持空闲。应看到独立 C 测试、故障注入、横移、倒车、转向 90° 和 180°、ROS 2 断流测试均 PASS。最后一项在模拟车体范围内主动注入障碍，出现锁停错误并打印 body obstacle zero 的 PASS 属于预期。仿真只验证命令与反馈链路，轮速和停车精度还需带载测试。

旁听导航时，在第 6 步发目标前另开终端执行 `./run.sh drive-preview`，等看到“使用模拟 CAN”。再开一个终端执行以下命令。

```bash
cd ~/up_ws
source env.sh
ros2 topic echo /br/preview/drive_status
```

1. 空闲时显示 READY。选择目标后检查 RUNNING、序号和四轮转速，顺序为左前、右前、左后、右后，单位为电机转子 rpm。正反号受安装方向影响。
2. 停止或取消时检查目标转速归零，反馈转速允许滞后。上位机 100 ms 没收到新速度只发失能零帧，下位机独立执行 150 ms 接收超时。READY 表示无驱动请求或可接受新指令，不证明已经物理停稳。
3. `bad` 列出异常轮，`flags` 的位值 1、2、4 分别表示速度、加速度、电流限幅。故障时对照 [通信约定](docs/engineering.md) 排查。Ctrl+C 停止旁听。测试不会更新真实 TF，也不会代替遥控手移动车辆。

下位机参数在 `~/br_ws/BR-main/User/Config/Chassis_drive_config.h`。该目录仅供旧版离线仿真。当前 BR 实车接口见下节。

### A.2 USART2 串口联调

菜单 20～22 独立启动，导航预览、重试、仿真不接实车。当前 BR 1ffffd3 尚未实现协议，需下位机同学完成 [USART2.md](docs/USART2.md) 后再做硬件步骤。

1. 离线先执行以下命令。8 应打印 PTY PASS，覆盖分帧、坏 CRC 和断流。缺少 serial 时安装 python3-serial。

```bash
cd ~/up_ws
./run.sh link
ls -l /dev/serial/by-id/
nano settings.local.sh
```

2. 将实际设备写成 `BR_SERIAL_PORT=/dev/serial/by-id/实际名称`。确认电平、交叉接线和串口权限，禁用动力。A 执行 `./run.sh serial-check`（20），只发失能帧。B 执行以下命令。应看到 READY、seq 递增、target_rpm 全零、bad_wheels 为空。若 OFF 或超时，检查下位机授权模式、波特率、收发方向和 CRC，禁止跳过握手。Ctrl+C 关闭 20 释放端口。

```bash
cd ~/up_ws
source env.sh
ros2 topic echo /br/serial/status
```

3. 仅在下位机接管、断流停车、急停独立验收后做架空联调。隔离回放和其他 ROS 发布者，确认夹爪和车轮周围无人。A 执行 `./run.sh serial-nav`（21），按正文核对定位和点云。B 执行 `./run.sh serial-drive`（22）并手输 ARM，等待 READY。C 执行 `./run.sh goal`（6）选择短距离目标，观察 RUNNING、轮向和限幅，立即取消并确认 READY、目标归零和实际停稳。架空时车体不移动，不能等待自动到点。普通菜单 2 只发预览，无法驱动 22。
4. 验证断开速度源、拔串口和遥控接管。失联后检查下位机实测停驱时间，不能凭上位机日志认定已停车。故障后先急停、取消旧任务、关闭 21 和 22，排故后重新握手，禁止带旧目标重启。正常结束先取消目标，再关 22，最后关 21。串口模式未接入自动重试或机构动作。


## 附录 B　CSV 标定备用入口

仅在地图目录没有 alignment.yaml 时用此入口。参照[列格式](field/points.example.csv)创建 `field/points.csv`，示例为合成数字，不可直接用于现场。每行依次填角色、map XYZ、field XYZ，单位米。至少两行 fit 和一行独立 check，按第 4 步自行核对基线和检查点。命令行参数独立于菜单的 SITE 与 MAX_ERROR。

```bash
source env.sh
ros2 run br_bringup calibrate maps/school field/points.csv --max-error 0.03
```

确认输出 `fit max`、`check max` 合格且生成 alignment.yaml。有 waypoints.yaml 时还会导出只含实测节点、边集为空的 field_points.json。需要模板与实测对照时再运行 `./run.sh points` 选 6。
