"""Local ROS rehearsal only. No motor endpoint, emergency stop or match radio."""
import argparse
import fcntl
import json
import math
import os
from pathlib import Path
import secrets
import select
import signal
import subprocess
import sys
import termios
import time
import tty

from ament_index_python.packages import get_package_share_directory
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import Twist, PoseStamped
from nav_msgs.msg import Odometry, Path as NavPath
from std_msgs.msg import Bool, String
import yaml

from .geometry import digest, extrinsics, pose
from .interlock import Interlock
from .pause_console import PauseConsole
from .selector import matrix, stamp_id

ZONES = ('ground1','ground2','l1')
LIO_CONFIG = 'mid360_03_front.yaml'
LATCH = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)


def preflight(root, args):
    if args.mode in ('slam','odom') and not args.fixture:
        raise ValueError('无图演练需要实测定位工装及 --fixture 确认，不能在区内任意摆放')
    if 'l1' in (args.start, args.return_to) and not args.l1_qualified:
        raise ValueError('L1 演练需要显式模拟已完全进入 L1 一次，使用 --l1-qualified')
    field = root/'field'
    starts = yaml.safe_load((field/'start_poses.yaml').read_text()) or {}
    for zone in (args.start, args.return_to):
        key = args.team+'_'+zone
        if key not in starts:
            raise ValueError('缺实测底盘位姿 '+key)
        pose(starts[key])
    graph = json.loads((field/'topology_map.json').read_text())
    if not graph['nodes'] or not graph['edges'] or not all(e.get('verified') is True for e in graph['edges']):
        raise ValueError('缺核验过的拓扑边')
    if args.mode not in ('slam','odom'):
        folder = root/'maps'/args.site
        calib = yaml.safe_load((folder/'alignment.yaml').read_text())
        pose(calib['field_from_map'])
        if digest(folder/'map.pcd') != calib['map_sha256']:
            raise ValueError('地图签名不匹配，拒绝退回无图模式')
        for key in ('fit_max_m','check_max_m'):
            if not 0 <= float(calib[key]) <= args.max_error:
                raise ValueError('地图标定误差超限 '+key)
    robot = yaml.safe_load((field/'robot.yaml').read_text())
    config = Path(get_package_share_directory('fastlio2'))/'config'/LIO_CONFIG
    return extrinsics(robot, yaml.safe_load(config.read_text()))[0]


class Rehearsal(Node):
    def __init__(self, root, args, body_base):
        super().__init__('br_retry_preview')
        self.args, self.root, self.ib = args, root, body_base
        self.lock = Interlock(args.mode in ('auto','localization'), loop_free=args.mode=='odom')
        self.child = self.shutdown_at = None
        self.folder = root/'log'/'retry'/(time.strftime('%Y%m%d_%H%M%S')+'_'+secrets.token_hex(3))
        self.folder.mkdir(parents=True)
        self.events = (self.folder/'events.jsonl').open('x', buffering=1)
        self.console = PauseConsole(self.folder.parent) if args.ssh_console else None
        self.link = not args.ssh_console
        self.subs, self.pubs = [], []
        self.preview = self.create_publisher(Twist, '/br/preview/cmd_vel', 1)
        self.status = self.create_publisher(String, '/br/retry/status', 1)
        self.source = self.create_publisher(String, '/br/position_source', LATCH)
        self.availability = [self.create_publisher(Bool, '/br/'+p+'_ready', 1)
                             for p in ('controller','planner')]
        self.create_subscription(String, '/nav_goal_name', self.on_goal, 1)
        self.create_subscription(String, '/nav_cancel', lambda m: self.pause('cancel'), 1)
        self.last_report, self.last_signature = 0., None
        self.create_timer(.02, self.check)

    def ns(self):
        return self.get_clock().now().nanoseconds

    def event(self, what, **extra):
        data = dict(event=what, monotonic=time.monotonic(), stamp=self.ns(), epoch=self.lock.epoch,
                    state=self.lock.state, reason=self.lock.reason, **extra)
        self.events.write(json.dumps(data, ensure_ascii=False)+'\n')

    def launch(self, zone):
        # The parent, timer, raw sensor driver, and confirmed history survive.
        # All state contaminated by moving a robot is private to this session.
        self.zone = zone
        self.payload = self.args.payload if self.lock.epoch == 1 else self.args.return_payload
        self.session = 'e'+secrets.token_hex(6)
        prefix = '/br/retry/'+self.session
        self.start_ns = self.ns()
        self.armed_ns = self.goal_ns = self.stop_ns = self.path_ns = 0
        self.stop_tokens, self.acks = set(), set()
        self.last_raw = None
        self.source.publish(String(data='waiting'))
        self.goal_pub = self.create_publisher(String, prefix+'/nav_goal_name', 1)
        self.cancel_pub = self.create_publisher(String, prefix+'/nav_cancel', 1)
        self.pubs = [self.goal_pub, self.cancel_pub]

        def sub(cls, topic, cb, depth=5):
            self.subs.append(self.create_subscription(cls, prefix+topic, cb, depth))
        sub(String, '/br/position_source', self.on_source, LATCH)
        sub(String, '/nav_stopped', self.on_ack)
        sub(NavPath, '/nav_path', self.on_path)
        sub(String, '/br/navigation_result', self.on_result)
        sub(Bool, '/br/controller_ready', lambda m: self.lock.signal('controller',m.data,time.monotonic()), 1)
        sub(Bool, '/br/planner_ready', lambda m: self.lock.signal('planner',m.data,time.monotonic()), 1)
        sub(Odometry, '/fastlio2/lio_odom', self.on_odom)
        sub(DiagnosticArray, '/fastlio2/quality', self.on_quality)
        sub(Twist, '/br/preview/cmd_vel', self.on_raw, 1)
        if self.lock.mapped:
            sub(PoseStamped, '/localizer/matched_pose', self.on_fix)
            sub(Bool, '/localizer/match_status', self.on_match)
        args = dict(retry_session=self.session, mode='auto' if self.lock.mapped else self.args.mode,
                    site=self.args.site, team=self.args.team, start=zone, sensor='false',
                    camera='false', payload=self.payload, timeout=self.args.timeout,
                    process_on_input='true', lio_config=LIO_CONFIG, loop_z_sigma_deg=2.5)
        if self.args.wide_retry and self.lock.epoch > 1:
            args['wide_retry']='true'
        cmd = ['ros2','launch','br_bringup','br.launch.py']+[f'{k}:={v}' for k,v in args.items()]
        with (self.folder/(self.session+'.log')).open('x') as log:
            self.child = subprocess.Popen(cmd, stdin=subprocess.DEVNULL, stdout=log,
                                          stderr=subprocess.STDOUT, start_new_session=True)
        self.event('launch', options=args)
        self.shutdown_at = None

    def on_source(self, msg):
        if self.lock.state in ('CARRY','END'):
            return
        self.lock.source = msg.data
        self.source.publish(msg)
        self.check()

    def fresh(self, ns, after=0, ttl=.35):
        return ns >= max(after, self.start_ns) and -50000000 <= self.ns()-ns <= ttl*1e9

    def on_odom(self, msg):
        ns = stamp_id(msg.header.stamp)
        # A stale first packet is not a pose. Before any anchor exists, do
        # exactly what the selector does: wait for a fresh observation. Once
        # tracking, a gap locks the session even if odometry later returns.
        if (not self.lock.armed_this_epoch and self.lock.last is None
                and self.ns()-ns > 350000000):
            self.event('stale_during_discovery',age_ms=round((self.ns()-ns)/1e6,1))
            self.lock.signal('odom',False,time.monotonic())
            return
        try:
            if (msg.header.frame_id,msg.child_frame_id) != ('odom','body') or not self.fresh(ns):
                raise ValueError('wrong frame or clock')
            p = msg.pose.pose
            self.lock.sample(ns, matrix(p.position,p.orientation) @ self.ib, time.monotonic())
        except ValueError:
            self.event('bad_odometry',age_ms=round((self.ns()-ns)/1e6,1),seq_stamp=ns)
            self.lock.invalid('odom_frame_or_stamp', True)

    def on_fix(self, msg):
        ns = stamp_id(msg.header.stamp)
        if msg.header.frame_id == 'map' and self.fresh(ns):
            self.lock.fix(ns,time.monotonic())
        else:
            self.lock.signal('icp',False,time.monotonic())

    def on_match(self, msg):
        if not msg.data:
            self.lock.signal('icp',False,time.monotonic())
            self.check()

    def on_quality(self, msg):
        ns = stamp_id(msg.header.stamp)
        reason = 'invalid_diagnostic'
        if (msg.header.frame_id == 'body' and self.fresh(ns) and
                len(msg.status) == 1 and msg.status[0].name == 'lio'):
            s = msg.status[0]
            reason = '' if s.level == s.OK and s.message == 'ok' else s.message or reason
        if reason and reason != 'initializing':
            self.event('quality_fault',fault=reason,age_ms=round((self.ns()-ns)/1e6,1),
                       seq_stamp=ns,frame=msg.header.frame_id,diagnostic=[s.message for s in msg.status])
        self.lock.quality(ns,reason,time.monotonic())

    def on_goal(self, msg, info):
        name = msg.data.strip()
        if (self.armed_ns and self.fresh(info['source_timestamp'],self.armed_ns)
                and self.lock.accept_goal(name,time.monotonic())):
            self.goal_ns, self.path_ns = self.ns(), 0
            self.last_raw = time.monotonic()
            self.goal_pub.publish(String(data=name))
            self.event('accept_goal', goal=name)
        else:
            self.event('reject_goal', goal=name)

    def on_result(self, msg, info):
        if not self.fresh(info['source_timestamp'],self.goal_ns):
            return
        try:
            result = json.loads(msg.data)
            if self.lock.result(result['goal'],result['state'],time.monotonic()):
                self.event('navigation_result', result=result)
        except (KeyError,TypeError,ValueError):
            self.lock.invalid('bad_navigation_result')
        self.check()

    def on_path(self, msg):
        ns = stamp_id(msg.header.stamp)
        if msg.header.frame_id != 'field':
            return
        if msg.poses and self.lock.goal and ns >= self.goal_ns:
            self.path_ns = ns
        elif not msg.poses and self.lock.pending_stop and self.stop_ns and ns >= self.stop_ns:
            self.stop_tokens.add(f'{ns//10**9}.{ns%10**9:09d}')
            self.check_ack()

    def on_ack(self, msg):
        if self.lock.pending_stop and self.stop_ns:
            self.acks.add(msg.data)
            self.check_ack()

    def check_ack(self):
        if self.stop_tokens & self.acks:
            self.lock.pending_stop = False
            self.stop_ns = 0
            self.event('controller_cancel_ack')

    def on_raw(self, msg, info):
        now = time.monotonic()
        self.check_console(now)
        if (not self.link or self.lock.state != 'RUN' or self.lock.tick(now) or not self.lock.goal
                or not self.path_ns or not self.fresh(info['source_timestamp'],self.path_ns,.10)):
            return
        if not all(math.isfinite(x) for v in (msg.linear,msg.angular) for x in (v.x,v.y,v.z)):
            self.pause('invalid_command')
            return
        self.last_raw = now
        self.preview.publish(msg)

    def pause(self, reason):
        self.lock.hold(reason)
        self.check()

    def stop_child(self):
        if self.child and self.shutdown_at is None:
            self.shutdown_at = time.monotonic()
            self.source.publish(String(data='waiting'))
            if self.child.poll() is None:
                self.child.send_signal(signal.SIGINT)

    def reap(self):
        if self.child is None:
            return
        if self.child.poll() is None:
            if self.shutdown_at is not None and time.monotonic()-self.shutdown_at > 8.:
                os.killpg(self.child.pid,signal.SIGTERM)
            return
        if self.shutdown_at is None:
            self.lock.invalid('launch_exited', True)
            self.event('child_exited', code=self.child.returncode)
        for sub in self.subs:
            self.destroy_subscription(sub)
        for pub in self.pubs:
            self.destroy_publisher(pub)
        self.subs.clear()
        self.pubs.clear()
        self.child = None

    def check_console(self, now):
        if not self.console:
            return
        lock = self.lock
        key = self.console.poll(now, lock.state)
        if self.link != self.console.alive:
            self.link = self.console.alive
            self.event('console',connected=self.link,link_reason=self.console.reason,
                       max_poll_gap_ms=round(1000*self.console.max_poll_gap,1))
            if not self.link and lock.state in ('RUN','HOLD'):
                lock.hold('console_lost')
        if key == 's' and lock.state == 'RUN':
            lock.hold('remote_pause')
            self.event('remote_pause')
        elif key == 'r':
            if (self.link and lock.state == 'HOLD' and lock.reason=='remote_pause'
                    and lock.deadline is not None and lock.start(now)):
                self.armed_ns = self.ns()
                self.event('remote_resume')
            else:
                self.event('remote_resume_denied')

    def check(self):
        now = time.monotonic()
        lock = self.lock
        self.reap()
        self.check_console(now)
        if lock.state == 'RUN' and lock.goal and now-self.last_raw > (.25 if self.path_ns else 2.):
            lock.hold('missing_controller_command')
        wait_for = lock.tick(now)
        if lock.state != 'RUN' or not lock.goal or wait_for:
            self.preview.publish(Twist())
        if lock.state != 'RUN':
            self.armed_ns = self.path_ns = 0
        if lock.pending_stop and not self.stop_ns and self.child and self.shutdown_at is None:
            self.stop_ns = self.ns()
            self.stop_tokens.clear()
            self.acks.clear()
            self.cancel_pub.publish(String(data='stop'))
            self.event('cancel')
        if lock.state in ('CARRY','END'):
            self.stop_child()
        if not wait_for and not self.link:
            wait_for = 'waiting_for_console'
        can_start = not wait_for and lock.state in ('CHECK','HOLD') and self.child is not None
        signature = (lock.epoch, lock.state, lock.reason, wait_for, lock.goal, can_start, self.child is None)
        if signature != self.last_signature or now-self.last_report >= .1:
            detail = dict(epoch=lock.epoch, session=self.session, zone=self.zone, source=lock.source,
                          simulated_payload=self.payload,
                          state=lock.state, reason=lock.reason, wait=wait_for, can_start=can_start,
                          pending_stop=lock.pending_stop, console_ok=self.link, stopped_graph=self.child is None,
                          remaining_s=max(0.,lock.deadline-now) if lock.deadline else 180.,
                          penalty_s=max(0.,lock.earliest-now), goal=lock.goal,
                          interrupted=lock.interrupted, arrivals=lock.completed)
            self.status.publish(String(data=json.dumps(detail,ensure_ascii=False)))
            for pub in self.availability:
                pub.publish(Bool(data=not wait_for and lock.state == 'RUN' and not lock.goal))
            if signature != self.last_signature:
                self.event('status', detail=detail)
                print(f"[{lock.epoch}] {lock.state} {lock.reason} {wait_for} {lock.goal}",
                      '可按 r' if can_start else '', '已撤销子进程' if not self.child else '', flush=True)
            self.last_signature, self.last_report = signature, now

    def key(self, key):
        self.check()
        now = time.monotonic()
        if key == 's':
            self.pause('pause')
        elif key in ('v','b') and self.lock.carry(key=='b'):
            self.stop_child()
        elif key == 'p' and self.child is None and self.lock.placed(now):
            self.launch(self.args.return_to)
        elif key == 'r' and self.link and self.child is not None and self.lock.start(now):
            self.armed_ns = self.ns()
        elif key == 'q':
            self.lock.finish()
        else:
            self.event('key_rejected', key=key)
            return
        self.event('key', key=key)
        self.check()

    def close(self):
        self.lock.finish()
        if rclpy.ok():
            self.preview.publish(Twist())
            self.stop_child()
        if self.child and self.child.poll() is None:
            self.child.send_signal(signal.SIGINT)
            try:
                self.child.wait(timeout=8)
            except subprocess.TimeoutExpired:
                os.killpg(self.child.pid,signal.SIGTERM)
                self.child.wait(timeout=5)
        self.event('end', arrivals=self.lock.completed, interrupted=self.lock.interrupted)
        if self.console:
            self.console.close()
        self.events.close()
        self.destroy_node()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--mode', choices=['auto','localization','slam','odom'],default='auto')
    parser.add_argument('--team', choices=['red','blue'],default='blue')
    parser.add_argument('--start', choices=ZONES,default='ground1')
    parser.add_argument('--return-to', choices=ZONES)
    parser.add_argument('--site', choices=['school','test','match'],default='school')
    parser.add_argument('--payload', choices=['empty','earth','sky'],default='empty')
    parser.add_argument('--return-payload',choices=['empty','earth','sky'],
                        help='仅模拟预先已确认的回区载荷，不能替代夹爪反馈')
    parser.add_argument('--timeout',type=float,default=5.)
    parser.add_argument('--max-error',type=float,default=.03)
    parser.add_argument('--ssh-console', action='store_true',help='训练电脑心跳缺失时锁停预览')
    parser.add_argument('--wide-retry',action='store_true',help='仅在有图搬运回区后的新会话尝试大偏差配准')
    parser.add_argument('--fixture',action='store_true')
    parser.add_argument('--l1-qualified',action='store_true')
    args = parser.parse_args()
    if args.wide_retry and args.mode not in ('auto','localization'):
        parser.error('--wide-retry 只适用于有图重试')
    args.return_to = args.return_to or args.start
    if args.return_payload is None and args.payload=='empty':
        args.return_payload = 'empty'
    if args.return_payload is None:
        parser.error('带载演练需赛前预设回区模拟载荷 --return-payload，未知时不得推定为空爪')
    if ((args.start!='l1' and args.payload!='empty') or
            (args.return_to!='l1' and args.return_payload!='empty')):
        parser.error('地面区按空载处理，带件回地面须先核实裁判口径')
    if args.return_payload not in ('empty',args.payload):
        parser.error('不能借重试新增或交换夹持物')
    if os.environ.get('ROS_AUTOMATIC_DISCOVERY_RANGE') != 'LOCALHOST':
        parser.error('仅限本机独立 ROS 域')
    if not all(math.isfinite(v) and v>0 for v in (args.timeout,args.max_error)):
        parser.error('无效超时或误差限制')
    root = Path(os.environ['UP_WS'])
    try:
        ib = preflight(root,args)
    except (ValueError,OSError,KeyError,TypeError,yaml.YAMLError) as error:
        parser.error(str(error))
    (root/'log'/'retry').mkdir(parents=True,exist_ok=True)
    with (root/'log'/'retry'/'.session').open('a') as lease:
        fcntl.flock(lease,fcntl.LOCK_EX | fcntl.LOCK_NB)
        rclpy.init()
        node = Rehearsal(root,args,ib)
        old = termios.tcgetattr(sys.stdin) if sys.stdin.isatty() else None
        try:
            if old:
                tty.setcbreak(sys.stdin)
            print('仅本机无动力预览。s 暂停，v 主动或 b 强制搬运，p 回区摆正，r 模拟获准启动，q 结束。',flush=True)
            print('模拟载荷（无夹爪反馈）',args.payload,'回区后',args.return_payload,flush=True)
            print('演练记录',node.folder,flush=True)
            node.launch(args.start)
            while rclpy.ok() and node.lock.state != 'END':
                if select.select([sys.stdin],[],[],0)[0]:
                    keys = os.read(sys.stdin.fileno(),64)
                    if not keys:
                        node.key('q')
                    else:
                        for key in keys.decode('ascii',errors='ignore').lower():
                            if key in 'svbprq':
                                node.key(key)
                rclpy.spin_once(node,timeout_sec=.01)
        except (KeyboardInterrupt,rclpy.executors.ExternalShutdownException):
            pass
        finally:
            if old:
                termios.tcsetattr(sys.stdin,termios.TCSADRAIN,old)
            node.close()
            rclpy.try_shutdown()


if __name__ == '__main__':
    main()
