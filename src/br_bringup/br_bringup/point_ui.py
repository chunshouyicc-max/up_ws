"""Mapping-only UI. All live numbers come from the same serialized PGO snapshot."""
from contextlib import contextmanager
import select
import sys

import numpy as np

from .geometry import xyzrpy


def groups(start, known):
    team = start.split('_')[0]
    side = 'E' if team == 'blue' else 'W'
    zones = {team+'_ground1': '地面启动一', team+'_ground2': '地面启动二', team+'_l1': 'L1 重试'}
    return [
        ('地面', [('G_start_out','出发过渡'), ('G_stairs_in','阶梯入口'), ('G_transfer','传递区'),
                  ('G_storage','储存区'), ('G_turn_01','转角一'), ('G_turn_02','转角二')]),
        ('坡道', [('G_ramp_in','地面入口'), ('L1_ramp_out','L1 出口')]),
        ('L1 平台', [('L1_pick','取物'), ('L1_handover','TR 后爪交接'), ('L1_wait','等待 TR'),
                    ('L1_sky_pre','天空预抓取'), ('L1_climb_in','爬楼入口'),
                    ('L1_tower_N'+side,'本方北塔'), ('L1_tower_S'+side,'本方南塔'), ('L1_observe','观察')]),
        ('完整 L2', [('L2_climb_out','爬楼出口'), ('L2_NW_work','西北塔'), ('L2_NE_work','东北塔'),
                    ('L2_SW_work','西南塔'), ('L2_SE_work','东南塔'), ('中心操作位','中心'),
                    ('L2_observe','观察'), ('L2_exit','离开前停车')]),
        ('公共区域', [('L1_public_N','北侧参考'), ('L1_public_S','南侧参考')]),
        ('启动与重试', [(start, '当前启动位')] + [(k,v) for k,v in zones.items() if k != start]),
        ('中间途经点', [('Via_01','途经一'), ('Via_02','途经二'), ('Avoid_01','备用绕行')]),
        ('精度测试', [('A_return','返回起点'), ('B','检查 B'), ('C','检查 C'), ('D','检查 D'),
                     ('Ref_01','参考一'), ('Ref_02','参考二'), ('Ref_03','参考三')]),
        ('自定义', None),
        ('已有目标与拓扑节点', [(k,'已有') for k in dict.fromkeys(known)]),
    ]


def pick(title, labels):
    print(title)
    for i, label in enumerate(labels, 1):
        print(f' {i}. {label}')
    while True:
        value = input('编号（0 返回）> ').strip()
        if value.isdecimal() and 0 <= int(value) <= len(labels):
            return int(value)-1
        print('无效编号，请重新选择')


def point_name(start, known):
    options = groups(start, known)
    while True:
        i = pick('选择打点区域', [k for k,_ in options])
        if i < 0:
            return None
        label, items = options[i]
        if items is None:
            name = input('自定义点名（回车返回）> ').strip()
            if name:
                return name
        elif items:
            j = pick(label+' · 停稳约 1 秒再确认', [f'{text}  {key}' for key,text in items])
            if j >= 0:
                return items[j][0]
        else:
            print('尚无已知目标或拓扑节点')


def pose_line(values):
    x,y,z,r,p,h = xyzrpy(np.asarray(values).reshape(4,4))
    return (f'XYZ(m) {x:+.3f} {y:+.3f} {z:+.3f}  '
            f'Roll {np.degrees(r):+.2f}° Pitch {np.degrees(p):+.2f}° Yaw {np.degrees(h):+.2f}°')


def summary(result):
    key = result.key_count-1 if result.key_count else '—'
    reason = {'Stale scan':'数据过期', 'Wait for a stationary scan window':'等待稳定窗口',
              'Motion or scan gap: hold still and retry':'移动或丢帧，请停稳'}.get(
                  result.stationary_error, result.stationary_error)
    current = pose_line(result.current_pose) if len(result.current_pose) else '等待同步位姿'
    return (f'{result.frame} ← base_link  最新关键帧 #{key}（共 {result.key_count}） '
            f'回环 {result.loop_count}  在录 {len(result.names)}  窗口 {result.window_scans} 帧\n'
            f'{reason or "已稳定"}  {current}  t={result.latest_stamp:.3f}')


def details(result):
    for i, name in enumerate(result.names):
        print(f'{i+1}. {name}  关键帧 #{result.keys[i]}  {result.scans[i]} 帧  '
              f't={result.stamps[i]:.3f}  {pose_line(result.poses[16*i:16*i+16])}')


@contextmanager
def connection():
    import rclpy
    from interface.srv import Waypoint
    rclpy.init()
    node = rclpy.create_node('br_point_menu')
    try:
        client = node.create_client(Waypoint, '/pgo/waypoint')
        if not client.wait_for_service(timeout_sec=3):
            raise ValueError('未连接 /pgo/waypoint，请先启动建图并核对 ROS 域')

        def request(action, name=''):
            future = client.call_async(Waypoint.Request(action=action, name=name))
            rclpy.spin_until_future_complete(node, future, timeout_sec=4)
            if not future.done():
                raise ValueError('未收到确认，先选 2 检查点名及时间戳再操作')
            result = future.result()
            if not result.success:
                raise ValueError(result.message)
            return result
        yield request
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def live(action, name=''):
    with connection() as request:
        result = request(action, name)
        print('已确认，当前点位', list(result.names))
        print(summary(result))
        details(result)
        return list(result.names)


def monitor():
    with connection() as request:
        while True:
            text = summary(request('status'))
            print(('\033[2J\033[H' if sys.stdout.isatty() else '') + text +
                  '\n回车退出监看，不结束建图', flush=True)
            if select.select([sys.stdin], [], [], .5)[0]:
                sys.stdin.readline()
                return
