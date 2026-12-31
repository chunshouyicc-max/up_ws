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
- 雷达必须刚性固定。当前假定相对底盘前移 0.35 m、高 0.70 m、下俯 15°。打点记录底盘中心在支撑面上的投影及车头方向，安装不符会影响打点。地面用胶带标记 A、B、C、D 的中心和车头方向，便于回放检查。未测 field 坐标可先建图，不用编造启动位姿。

## ② A 启动建图，C 确认有数据

A 执行并保持静止数秒。**保存核验完成前不要结束 A。**

```bash
./run.sh map
```

C 逐条执行。持续显示时观察数秒，用 Ctrl+C 结束当前检查。

```bash
ros2 topic hz /livox/lidar
ros2 topic hz /livox/imu
ros2 topic hz /fastlio2/lio_odom
ros2 run tf2_ros tf2_echo map base_link
ros2 service list | grep -E '^/pgo/(waypoint|save_maps)$'
```

点云约 10 Hz、IMU 约 200 Hz。里程计和 TF 时间持续更新，静止无明显漂移，两个服务都存在后再开车。建图时 TF 到 map 为止，没有 field 属正常。可用 `rviz2` 查看，Fixed Frame 选 map，添加 PointCloud2 的 /fastlio2/world_cloud 和 MarkerArray 的 /pgo/loop_markers。无数据、重影或持续初始化失败见 [传感器验收](order.md#mapping)。

检查完成后可在 C 执行 `./run.sh point-status`（主菜单 33）保持实时监看。约每半秒显示 map 下底盘 XYZ、Roll/Pitch/Yaw、最新关键帧编号及总数、已接受回环次数、在录点数与停车窗口状态。提示数据过期时显示的是最后一帧，不能当作当前有效位姿。回车退出监看。也可在打点菜单选 16，回车返回。

## ③ B 停车打点，遥控手按路线行驶

```bash
./run.sh points
```

等同于 `./run.sh` 主菜单 3。以下数字从打点菜单开始。**每次停稳约 1 秒再选点，等“已确认，当前点位”后才继续移动。** 位置和朝向一起记录，名称只作为标签。

| 位置 | 当前蓝方配置按键，每步回车 | 要点 |
|---|---|---|
| A 起点 | 1 → 6 启动与重试 → 1（blue_ground1）→ 2 | 核对列表有 blue_ground1 |
| B 转角前 | 1 → 8 精度测试 → 2（B） | 记录通行方向 |
| C 操作位 | 1 → 8 → 3（C） | 按真实操作朝向停车，预留夹爪空间 |
| D 返回通道 | 1 → 8 → 4（D） | 选可通行的路线 |
| 返回 A | 2，核对四个名称 | 不重复记录 blue_ground1。想额外检查闭合时按相同中心和朝向用 1 → 8 → 1 另记 A_return |

首测只走已确认有地板的蓝方区域，不跨越缺失半场。切换启动位后，6 组第一项始终是当前启动名。建议 B、C、D 中至少一个离 A 较远，另一个不在同一直线上，以便以后独立核查 field。能测到实际场地坐标时同步记录。路线上每个需要停车或转向的位置都可以再加点。

- 同名纠错选 **15** → 核对旧点明细并选点 → 新位置停稳 → 输入大写 `REPLACE`。拒绝采样时保留旧点。选 2 核对新时间和坐标。只有彻底移除点才用 3 和 DELETE。若没收到确认先选 2，避免重名。B 按 0 退出后可以重开，只要 A 没停。
- 打点窗口最长 0.60 秒，至少 4 帧、跨度 ≥0.28 秒，帧间隔 ≤0.22 秒。相对最新帧移动超过 2.5 cm、旋转超过约 2°、数据过期或重名会被拒绝。若提示 Stale scan，检查传感器时间与主机时间、里程计更新。
- 回环候选要求时间差超过 60 秒、半径 1 m 内且有新关键帧，还需通过配准与后端检查。平稳重复观察起点附近固定结构，停车等优化稳定。原地等一分钟不能保证回环。

## ④ B 保存，C 检查文件

在 B 打点菜单选 **4 保存地图**，或者退出菜单后执行 `./run.sh save`，二选一。等服务成功、打印 map.pcd 路径。保存失败先保留 A，排查磁盘和输出目录，部分写入也会导致下次拒绝覆盖。

在 C 执行，下面按示例四点核验。点名不同时修改 expected。

```bash
python3 - <<'PY'
from pathlib import Path
import yaml
p = Path('maps/school')
expected = {'blue_ground1','B','C','D'}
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

## 打点菜单速查

| 编号 | 功能 | 用法 |
|---|---|---|
| 1 | 停车打点 | 选预设名称或自定义，记录当前底盘位姿 |
| 2 | 在录明细 | 查看当前优化坐标、姿态、关键帧、采样帧数和时间戳 |
| 3 | 删除在录点 | 选择点并输入 DELETE |
| 4 | 保存地图 | 统一保存地图、关键帧和优化后的点位 |
| 5 | 两点标定＋独立检查 | 两个对应基准拟合，至少一个独立点检查 |
| 6 | 推算全部目标 | 按 field 标定生成候选，不能凭几个点推断未知路线 |
| 7 | 导入候选节点 | 检查位置和朝向后输入 ADD |
| 8 | 核验连边 | 实际双向可通行后输入 VERIFIED |
| 9 | 录入启动位姿 | 输入已测 field 坐标 x y z（米）和 yaw（度），SAVE |
| 10 | 生成四个建塔操作位 | 按塔位、距离和方向生成候选模板 |
| 11 | 添加已知目标 | 手工录入 field 下已知底盘位姿 |
| 12 | 单位姿＋远点校验 | 仅当完整朝向有可靠物理基准时使用 |
| 13 | 前天空 / 后双大地操作位 | 根据目标和夹爪偏移推算停车位，先实测偏移 |
| 14 | 设置途经行为 | auto 直行通过、pass 允许已核验弯道通过、stop 停车 |
| 15 | 同名重打 | 先核对旧点，停稳输入 REPLACE，失败保留原值 |
| 16 | 实时位姿监看 | 回车返回，另开终端可用 ./run.sh point-status |
| 0 | 退出 | 只退出菜单，不自动保存 |

**选 1 后**　1 地面、2 坡道、3 L1、4 完整 L2、5 公共区域、6 启动与重试、7 中间途经点、8 精度测试、9 自定义、10 已有目标与拓扑节点。按 0 返回上一层，自定义空输入返回。一级 9 手填 field 先验，1 → 6 → 1 记录当前启动点，两者独立。完整点名见 [order.md](order.md#record)。
