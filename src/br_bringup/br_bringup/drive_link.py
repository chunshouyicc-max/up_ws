"""Explicit loopback bridge. No remote address, automatic launch or velocity replay."""
from dataclasses import dataclass
import binascii
import math
import socket
import struct
import time

from .wire import SYNC, frame

STATUS_TYPE = 0x22
REPORT = struct.Struct('<HBBB4h4h3h')
REPORT_SIZE = REPORT.size + 6
STATES = ('OFF', 'READY', 'RUNNING', 'NO_LINK', 'EXPIRED', 'INVALID_FRAME',
          'FEEDBACK', 'OVERHEAT', 'CAN_ERROR', 'BAD_CONFIG', 'NEED_ZERO', 'TIMING', 'GYRO')
WHEELS = ('FL', 'FR', 'RL', 'RR')


@dataclass(frozen=True)
class Status:
    seq: int
    state: str
    flags: int
    bad_wheels: tuple
    target_rpm: tuple
    measured_rpm: tuple
    twist: tuple

    @classmethod
    def decode(cls, packet):
        if (len(packet) != REPORT_SIZE or packet[:4] != SYNC+bytes((REPORT.size, STATUS_TYPE))
                or binascii.crc_hqx(packet[2:-2], 0xffff) != int.from_bytes(packet[-2:], 'little')):
            raise ValueError('无效底盘回传帧或 CRC')
        seq, state, flags, bad, *v = REPORT.unpack(packet[4:-2])
        if state >= len(STATES) or bad > 15 or flags > 7:
            raise ValueError('未知底盘状态')
        return cls(seq, STATES[state], flags,
                   tuple(w for i, w in enumerate(WHEELS) if bad & (1 << i)),
                   tuple(v[:4]), tuple(v[4:8]), tuple(x/1000 for x in v[8:]))


class PreviewLink:
    """One report per command. Never resend the previous nonzero Twist."""
    def __init__(self, sock):
        if sock.family != socket.AF_INET or sock.getpeername()[0] != '127.0.0.1':
            raise ValueError('离线联调限定 127.0.0.1')
        self.sock = sock
        self.seq = 0
        self.ready = False

    def exchange(self, vx=0., vy=0., wz=0.):
        values = vx, vy, wz
        if not all(math.isfinite(v) and abs(v) <= 32.767 for v in values):
            self.exchange()
            raise ValueError('无效速度，已发送失能帧')
        enabled = any(values)
        if enabled and not self.ready:
            raise RuntimeError('请先发送零速度并确认 READY')
        self.seq = (self.seq + 1) & 65535
        self.ready = False
        deadline = time.monotonic() + .1
        try:
            self.sock.settimeout(.1)
            self.sock.sendall(frame(self.seq, *values, enabled=enabled))
            response = bytearray()
            while len(response) < REPORT_SIZE:
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    raise TimeoutError('底盘回传超时')
                self.sock.settimeout(remaining)
                part = self.sock.recv(REPORT_SIZE-len(response))
                if not part:
                    raise ConnectionError('底盘断开')
                response.extend(part)
            status = Status.decode(response)
            if status.seq != self.seq:
                raise ValueError('底盘回传序号不匹配')
            self.ready = status.state in ('READY', 'RUNNING')
            return status
        except (OSError, ValueError):
            self.sock.close()
            raise


def make_preview_node(link):
    """ROS subscription owns the stream. Idle timer can only send zero."""
    from rclpy.node import Node
    from geometry_msgs.msg import Twist, TwistStamped
    from std_msgs.msg import String

    class PreviewNode(Node):
        def __init__(self):
            super().__init__('br_drive_loopback')
            self.pub = self.create_publisher(String, '/br/preview/drive_status', 10)
            self.estimated = self.create_publisher(TwistStamped, '/br/preview/wheel_twist', 1)
            self.sub = self.create_subscription(Twist, '/br/preview/cmd_vel', self.on_cmd, 1)
            self.last = None
            self.idle = True
            self.send((0., 0., 0.))
            self.create_timer(.025, self.watchdog)

        def send(self, values):
            status = link.exchange(*values)
            self.last = status
            self.sent = time.monotonic()
            text = (f'{status.state} seq={status.seq} target={status.target_rpm} '
                    f'actual={status.measured_rpm} flags={status.flags} bad={status.bad_wheels}')
            self.pub.publish(String(data=text))
            if link.ready and not status.bad_wheels:
                msg = TwistStamped()
                msg.header.stamp = self.get_clock().now().to_msg()
                msg.header.frame_id = 'base_link'
                msg.twist.linear.x, msg.twist.linear.y, msg.twist.angular.z = status.twist
                self.estimated.publish(msg)
            if not link.ready:
                raise RuntimeError(text)

        def on_cmd(self, msg):
            values = msg.linear.x, msg.linear.y, msg.angular.z
            self.received = time.monotonic()
            self.idle = not any(values)
            self.send(values)

        def watchdog(self):
            now = time.monotonic()
            if ((self.idle and now - self.sent >= .05)
                    or (not self.idle and now - self.received >= .1)):
                self.send((0., 0., 0.))
                self.idle = True

    return PreviewNode()
