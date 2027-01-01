# BR 上位机入口 · 遥控建图与停车打点

**首测目标**　用遥控器走完同层闭环，把地图、关键帧和带朝向的停车点保存到同一批文件中。上位机只采集和记录。建图入口不会启动导航控制器或串口桥。保持其他导航、串口驱动和重复雷达驱动关闭。第一次不测爬楼、不搬车跨层。

| 要做什么 | 从哪里开始 |
|---|---|
| 第一次遥控建图 | 按本文 ①～⑤ 操作 |
| 所有启动命令 | `cd ~/up_ws` 后运行 `./run.sh`，或查 [order.md](order.md) |
| 点位转 field、规划路线 | [标定](order.md#align) → [节点与边](order.md#graph) → [预览导航](order.md#nav) |
| 相机和夹爪 | [D435 标定](order.md#calibration) · [串口接口](docs/USART2.md) |
| 工程与测试 | [README](README.md) · [测试索引](tests/README.md) |

**升级后首次使用**　先停止旧版建图和打点进程，在仓库根目录执行 `./build.sh`，确认 8 个包构建成功，重新开终端。新版扩展了 Waypoint 服务响应，不能混用旧版节点。当前默认是蓝方地面一号启动位；已有 settings.local.sh 会覆盖默认值，请检查其中的 TEAM 和 START。

## ① 首先检查雷达和保存目录

开三个终端，都先执行 `cd ~/up_ws`。A 留给建图，B 留给打点，C 用于检查。若在同一网络上还有其他队员运行 ROS，建议三个终端使用相同的独立 ROS 域和本机发现范围，见下方。已有自己的 ROS 域时保持一致即可。

```bash
cd ~/up_ws
export ROS_DOMAIN_ID=185 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
```

在 C 执行，以下示例按当前学校蓝方配置。

```bash
source env.sh
./run.sh
# 查看配置后输入 0 退出
ip -br -4 addr
ip route get 192.168.1.3
df -h .
ls -la maps/school
cat field/robot.yaml
```

- 默认 `SITE=school TEAM=blue START=ground1 SENSOR=true CAMERA=false`。个人改动放 settings.local.sh，切换场地时下文所有 school 路径同步替换。打点菜单启动后还会显示实际地图目录和启动位名。
- [雷达配置](src/livox_ros_driver2/config/MID360_config.json) 预设电脑有线口 192.168.1.66、雷达 192.168.1.3。接好网线并给雷达供电后，路由应显示实际雷达网口（本机内置口 enp109s0）与 `src 192.168.1.66`。若走 FlClash、Wi-Fi 或其他网卡，先核对雷达实际 IP，检查有线 IPv4、代理 TUN 的局域网绕过和路由，再启动。不要按示例盲改其他网卡。
- 保存目录可不存在或为空。发现旧文件就先归档整套地图，或选择空的 SITE 并在启动前统一配置。脚本拒绝覆盖非空目录。关键帧也占空间，确认磁盘余量，先做短路线。
- 雷达必须刚性固定。按 [BR3.0 CAD 名义外参](docs/BR3_extrinsics.md) 前移 160.187 mm、左偏 0.784 mm、高 629.547 mm、下俯 15°，首次打点前务必在正常行驶高度复测。打点记录底盘中心在支撑面上的投影及车头方向，安装不符会影响打点。用胶带标记启动位、坡前位置的底盘中心和车头方向，便于回放检查。未测 field 坐标可先建图，不用编造启动位姿。

## ② A 启动建图，C 确认有数据

A 执行并保持静止数秒。**保存核验完成前不要结束 A。**

```bash
./run.sh map-bag
```

C 逐条执行。持续显示时观察数秒，用 Ctrl+C 结束当前检查。

```bash
ros2 topic hz /livox/lidar
ros2 topic hz /livox/imu
ros2 topic hz /fastlio2/lio_odom
ros2 run tf2_ros tf2_echo map base_link
ros2 service list | grep -E '^/pgo/(waypoint|save_maps)$'
```

菜单 35 同时建图和录包。确认 rosbag2_recorder 已订阅 /livox/lidar 和 /livox/imu 后再开车。若仅想建图可改用菜单 1，勿重复启动。

点云约 10 Hz、IMU 约 200 Hz。里程计和 TF 时间持续更新，静止无明显漂移，两个服务都存在后再开车。建图时 TF 到 map 为止，没有 field 属正常。可用 `rviz2` 查看，Fixed Frame 选 map，添加 PointCloud2 的 /fastlio2/world_cloud 和 MarkerArray 的 /pgo/loop_markers。无数据、重影或持续初始化失败见 [传感器验收](order.md#mapping)。

检查完成后可在 C 执行 `./run.sh point-status`（主菜单 33）保持实时监看。约每半秒显示 map 下底盘 XYZ、Roll/Pitch/Yaw、最新关键帧编号及总数、已接受回环次数、在录点数与停车窗口状态。提示数据过期时显示的是最后一帧，不能当作当前有效位姿。回车退出监看。打点主屏也会自动刷新。

## ③ B 停车打点，遥控手按路线行驶

```bash
./run.sh points
```

等同于主菜单 3。取消了区域选择和途经点。初次建议只在蓝方地面录 1 和 2，沿安全路线返回原位观察回环，不另记返回点。上坡和 L2 在机械、场地和遥控条件允许时再连续采集，不能搬车拼接里程计。另起建图会话不能续写旧图。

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
| 13 | L1_climb_in | 可选，L1 对正台阶、尚未启动爬楼机构时 |

**每项只输编号，再按回车。** 4～11 均把车停在真实搭塔准备位置，摆好实际作业朝向。记录的是底盘中心和车头姿态，不输入塔中心，不再加减夹爪距离。每塔只保留一个实测姿态，换前后爪不会自动生成另一面。编号按图纸方向，和采集顺序无关。

- 屏幕约每 0.5 秒刷新，显示 map 下底盘 XYZ（米）、Roll/Pitch/Yaw（度）、时间戳、关键帧编号及总数、回环数、采样窗口和已录数量。等待“已稳定”后再按编号，成功显示“已确认”和本次位姿。未连接时各项为“未知”。数据过期时不可把最后一帧当成新位置。
- **L** 看明细，回车返回。点名按固定任务编号列出。回环后再查，坐标由优化后的关联关键帧重算。
- **R → 原编号 → REPLACE** 在新位置重打，先看原位姿。停车检查失败会保留旧点。重名数字不会覆盖。通信超时后先按 L 核对时间戳。
- **D → 编号 → DELETE** 删除在录点。**S** 保存本次地图和已录点，允许不足 12 个。**0** 退出界面，不自动保存。管理字母大小写均可，确认词使用大写。

- 打点窗口最长 0.60 秒，至少 4 帧、跨度 ≥0.28 秒，帧间隔 ≤0.22 秒。相对最新帧移动超过 2.5 cm、旋转超过约 2°、数据过期或重名会被拒绝。若提示 Stale scan，检查传感器时间与主机时间、里程计更新。
- 回环候选要求时间差超过 60 秒、半径 1 m 内且有新关键帧，还需通过配准与后端检查。平稳重复观察起点附近固定结构，停车等优化稳定。原地等一分钟不能保证回环。

**需要生成坡道时**　按 2 记录坡前水平地面，车头朝上坡方向。用遥控器连续正向上行，整车驶离坡面、保持朝向后在 L1 按 3。两点间不得倒车、搬车或绕行。重打 2 后要重新连续采集到 3。13 只标爬楼准备位，不能据此推断 L2 出口。尽量扫描完整 L2 四个立面和顶面。

## ④ B 保存，C 检查文件

在 B 打点菜单选 **S 保存地图**，或者退出菜单后执行 `./run.sh save`，二选一。等服务成功、打印 map.pcd 路径。保存失败先保留 A，排查磁盘和输出目录，部分写入也会导致下次拒绝覆盖。

在 C 执行，下面按地面首测两点核验。点名不同时修改 expected。

```bash
python3 - <<'PY'
from pathlib import Path
import yaml
p = Path('maps/school')
expected = {'blue_ground1','G_ramp_in'}
for f in ('map.pcd','poses.txt','waypoints.yaml'):
    assert (p/f).stat().st_size, f
d = yaml.safe_load((p/'waypoints.yaml').read_text())
n = len((p/'poses.txt').read_text().splitlines())
m = len(list((p/'patches').glob('*.pcd')))
print('位姿', n, '关键帧点云', m, '回环', d['loop_count'])
for name, item in d['points'].items():
    print(name, '关键帧', item['keyframe'], 'map XYZ 米', [r[3] for r in item['map_from_base'][:3]])
assert n == m and n > 0 and d['frame'] == 'map'
assert expected <= set(d['points']), expected - set(d['points'])
print('PASS 地图和示例点齐全')
PY
```

`loop_count=0` 仍可保存，但这轮没验证回环修正。点位保存时使用优化后的关键帧位姿重算，随后再发生回环不会更新磁盘上的旧文件。若补扫，保留 A，先归档整套旧输出再保存。

## ⑤ 收车和归档

确认保存检查通过，再在 B 输入 0，在 A 按 Ctrl+C。保留整套 maps/school 及当次安装、场地和起点记录。地图目录受 Git 忽略，推送代码不等于备份地图。首次遥控测试到这里即可。

## ⑥ 核对录包，再生成拓扑

等待建图终端退出、录包落盘。C 运行以下命令。确认雷达和 IMU 的消息数量及录制时长，原始包不代替 S 保存。

```bash
ros2 bag info "$(ls -td bags/school/*/ | head -1)"
./run.sh routes
```

查看 maps/school/routes-*/routes.png 和 graph.json 的 issues。首次地面短测可能缺少 L2 四面，这时保留地图和原包，使用人工标定后运行 `./run.sh routes --manual`。自动生成不开放通行，必须按 [order.md 第 3.3 节](order.md#auto-routes) 单独核验。菜单 39 只做跨层速度预览。先用 `./run.sh route-sim` 看合成例子，不会占用正式地图目录。

## 手工标定与同层导航入口

运行 `./run.sh field-menu`（主菜单 34），9 录入 field 启动先验，5 两点标定加独立检查，12 单位姿加远点检查，6 查看候选，7 导入实测停车节点，8 核验同层连边。只有两个地面点时不能完成两点加独立检查。详细条件见 [order.md](order.md#align)。**打点屏的 4 是录点，S 才是保存。**
