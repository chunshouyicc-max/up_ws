"""Mapping-only UI. All live numbers come from the same serialized PGO snapshot."""
from contextlib import contextmanager
import select
import os
from pathlib import Path
import sys
import subprocess

import numpy as np

from .geometry import xyzrpy


def tasks(team='blue'):
    return [
        (team+'_ground1', '地面启动'),
        ('G_ramp_in', '准备上坡'),
        ('L1_ramp_out', '坡顶交界'),
        ('L1_private_N', 'L1 私有北塔'),
        ('L1_private_S', 'L1 私有南塔'),
        ('L1_public_N', 'L1 公共北塔'),
        ('L1_public_S', 'L1 公共南塔'),
        ('L2_NW_work', 'L2 西北塔'),
        ('L2_NE_work', 'L2 东北塔'),
        ('L2_SW_work', 'L2 西南塔'),
        ('L2_SE_work', 'L2 东南塔'),
        (team+'_l1', 'L1 启动重试'),
        ('L1_climb_in', 'L1 爬楼准备（可选）'),
    ]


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


def details(result, slots):
    numbers = {name: i for i, (name, _) in enumerate(slots, 1)}
    for i, name in sorted(enumerate(result.names), key=lambda x: numbers.get(x[1],99)):
        print(f'{numbers.get(name,"旧")}. {name}  关键帧 #{result.keys[i]}  {result.scans[i]} 帧  '
              f't={result.stamps[i]:.3f}  {pose_line(result.poses[16*i:16*i+16])}')


@contextmanager
def connection():
    import rclpy
    from interface.srv import Waypoint
    rclpy.init()
    node = rclpy.create_node('br_point_menu')
    try:
        client = node.create_client(Waypoint, '/pgo/waypoint')

        def request(action, name=''):
            if not client.wait_for_service(timeout_sec=.35 if action=='status' else 2):
                raise ValueError('未连接 PGO，请启动建图并核对 ROS 域')
            future = client.call_async(Waypoint.Request(action=action, name=name))
            rclpy.spin_until_future_complete(node, future, timeout_sec=4)
            if not future.done():
                raise ValueError('未收到确认，先选 L 检查点名及时间戳再操作')
            result = future.result()
            if not result.success:
                raise ValueError(result.message)
            return result
        yield request
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


class LiveField:
    """Display-only estimates. Never publish competing field TF."""
    def __init__(self):
        from .half_field import read
        cfg = Path(os.environ['UP_WS'])/'field'
        self.team = os.environ['BR_TEAM']
        self.name = self.team+'_ground1'
        self.prior = (read(cfg/'start_poses.yaml') or {}).get(self.name)
        self.model = read(cfg/'arena_v4.yaml')
        self.limit = float(os.environ['BR_MAX_ERROR'])
        self.signature = None
        self.transform = None

    def update(self, request, state):
        from .half_field import seed, estimate
        if self.prior is None:
            return 'FIELD 无启动先验，半场需先用 field-menu 9 实测录入'
        if not state.key_count:
            return 'FIELD WAIT 等待关键帧'
        # Include mark timestamps: re-recording 1/2/3 can change the result
        # without creating another keyframe.
        signature = (state.key_count,state.loop_count,tuple(state.names),tuple(state.stamps))
        if signature != self.signature:
            snap = request('geometry')
            trajectory = np.asarray(snap.trajectory).reshape(-1,4,4)
            if not len(trajectory):
                return 'FIELD WAIT'
            marks = dict(zip(snap.names,np.asarray(snap.poses).reshape(-1,4,4)))
            self.transform = None
            try:
                initial = seed(marks.get(self.name, trajectory[0]),self.prior)
                self.transform = initial
                self.transform, report = estimate(
                    np.asarray(snap.map_xyz).reshape(-1,3), marks, dict(zip(snap.names,snap.keys)),
                    trajectory, self.model, self.team, self.prior, self.limit)
                self.label = '候选通过 '+''.join(report['faces_rms_m'])+' RMS最大 %.1fmm'%(1000*report['fit_max_m'])
            except ValueError as exc:
                self.label = '仅先验 '+str(exc)
            self.signature = signature
        text = 'FIELD '+self.label
        if self.transform is not None and len(state.current_pose):
            fb = self.transform @ np.asarray(state.current_pose).reshape(4,4)
            text += '\n估计 '+pose_line(fb.ravel())
        return text


def monitor():
    with connection() as request:
        field = LiveField()
        while True:
            state = request('list')
            text = summary(state)+'\n'+field.update(request,state)
            print(('\033[2J\033[H' if sys.stdout.isatty() else '') + text +
                  '\n回车退出监看，不结束建图', flush=True)
            if select.select([sys.stdin], [], [], .5)[0]:
                sys.stdin.readline()
                return


def screen(slots, result, notice, field_text=None):
    names = set(result.names) if result is not None else set()
    count = sum(key in names for key,_ in slots[:12])
    rows = [f'BR 停车位  {slots[0][0]}   主任务 {count}/12  另有可选 13' if result is not None
            else 'BR 停车位  未连接，记录状态未知']
    if result is not None:
        rows.append(summary(result))
        if field_text:
            rows.append(field_text)
    for i,(name,title) in enumerate(slots,1):
        state = ('已记录' if name in names else '未记录') if result is not None else '未知'
        rows.append(f'{i:2}. [{state}] {name:<16} {title}')
    rows += ['R 重打   D 删除   L 明细   S 保存地图   0 退出',
             '停稳约 1 秒后输入编号。塔位直接记录底盘停车姿态。', notice]
    return '\n'.join(rows)


def action(cmd, slots, request, save):
    if cmd == 'L':
        result = request('list')
        print(summary(result))
        details(result, slots)
        input('回车返回 > ')
        return ''
    if cmd == 'S':
        if not request('status').key_count:
            return '还没有关键帧，未保存'
        try:
            save()
        except subprocess.CalledProcessError as exc:
            if exc.returncode == 3:
                return '地图已保存，自动标定未通过，使用 field-menu 手动核验'
            raise
        return '地图及 field 保存成功，请核对 waypoints.yaml 后再停止建图'
    number = input('任务编号（0 取消）> ').strip() if cmd in ('R','D') else cmd
    if number == '0':
        return '已取消'
    if number not in {str(i) for i in range(1, len(slots)+1)}:
        return '请输入 1～13 或 R / D / L / S / 0'
    name = slots[int(number)-1][0]
    operation = {'R':'replace','D':'delete'}.get(cmd,'record')
    if operation != 'record':
        before = request('list')
        if name not in before.names:
            return f'{name} 尚未记录'
        i = list(before.names).index(name)
        print(name, '原位姿', pose_line(before.poses[16*i:16*i+16]))
        token = 'DELETE' if operation == 'delete' else 'REPLACE'
        if input(f'确认 {name} 请输入 {token} > ').strip() != token:
            return '已取消，保留原点'
    result = request(operation, name)
    if operation == 'delete':
        return f'已删除 {name}'
    i = list(result.names).index(name)
    return (f'已确认 {name}  关键帧 #{result.keys[i]}  {result.scans[i]} 帧\n'
            + pose_line(result.poses[16*i:16*i+16]))


def dashboard(team, save):
    slots = tasks(team)
    tty = sys.stdin.isatty() and sys.stdout.isatty()
    with connection() as request:
        field = LiveField()
        notice = ''
        while True:
            try:
                state = request('list')
                text = screen(slots, state, notice, field.update(request,state))
            except ValueError as exc:
                text = screen(slots, None, str(exc))
            print(('\033[2J\033[H' if tty else '') + text, end='\n选择 > ', flush=True)
            if tty and not select.select([sys.stdin], [], [], .5)[0]:
                continue
            line = sys.stdin.readline()
            if not line or line.strip() == '0':
                return
            try:
                notice = action(line.strip().upper(), slots, request, save)
            except (ValueError, OSError, subprocess.CalledProcessError) as exc:
                notice = '操作未完成：' + str(exc)
