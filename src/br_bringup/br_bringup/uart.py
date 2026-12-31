"""Dedicated BR USART2 transport. Never subscribe to preview or select a port automatically."""
from dataclasses import asdict
import binascii
import struct
import json
import math
import os
import time

import serial

from .drive_link import Status, REPORT_SIZE
from .wire import SYNC, frame

ACK_TIMEOUT = .040
COMMAND_AGE = .100
LIMITS = (1.2, 1.2, 2.0)


class Session:
    def __init__(self, port, drive=False):
        self.port = port
        self.drive = drive
        self.seq = 0
        self.pending = bytearray()
        self.ready = False
        self.active = False
        self.error = ''
        self.command = (0., 0., 0.)
        self.expires = 0.
        self.last_ack = None
        self.mechanism = None

    def trip(self, reason):
        self.error = self.error or reason
        self.ready = False
        self.active = False
        self.command = (0., 0., 0.)

    def update(self, values, age=0.):
        if not self.drive or not self.ready or self.error:
            return
        if not 0 <= age < COMMAND_AGE or not all(map(math.isfinite, values)):
            self.trip('速度过期、时间异常或非有限值')
            return
        scale = max(1., *(abs(v)/limit for v, limit in zip(values, LIMITS)))
        self.command = tuple(round(v/scale*1000)/1000 for v in values)
        self.expires = time.monotonic() + COMMAND_AGE - age

    def send(self, values=(0., 0., 0.)):
        self.seq = (self.seq + 1) & 65535
        packet = frame(self.seq, *values, enabled=any(values))
        if self.port.write(packet) != len(packet):
            raise IOError('串口短写')

    def receive(self, deadline):
        while time.monotonic() < deadline:
            while len(self.pending) >= 2:
                if not self.pending.startswith(SYNC):
                    del self.pending[0]
                    continue
                if len(self.pending) < 4:
                    break
                if self.pending[2:4] == b'\x06\x23':
                    if len(self.pending) < 12:
                        break
                    packet = self.pending[:12]
                    if binascii.crc_hqx(packet[2:-2], 65535) != int.from_bytes(packet[-2:], 'little'):
                        del self.pending[0]
                        continue
                    del self.pending[:12]
                    seq, lift, claw, climb, faults = struct.unpack('<H4B', packet[4:-2])
                    if seq == self.seq:
                        self.mechanism = dict(lift=lift, claw=claw, climb=climb, faults=faults)
                        if faults or climb not in (0, 1):
                            self.trip('机构故障或爬楼接管')
                    continue
                if self.pending[2:4] != b'\x1b\x22':
                    del self.pending[0]
                    continue
                if len(self.pending) < REPORT_SIZE:
                    break
                try:
                    status = Status.decode(self.pending[:REPORT_SIZE])
                except ValueError:
                    del self.pending[0]
                    continue
                del self.pending[:REPORT_SIZE]
                if status.seq == self.seq:
                    return status
            self.pending.extend(self.port.read(min(512, self.port.in_waiting or 1)))
        raise TimeoutError(f'USART2 回传超时 seq={self.seq}')

    def cycle(self):
        now = time.monotonic()
        if self.last_ack is not None and now - self.last_ack > COMMAND_AGE:
            self.trip('串口调度中断')
        if now >= self.expires and (self.active or any(self.command)):
            self.trip('导航速度断流')
        self.mechanism = None
        self.active = self.ready and any(self.command)
        try:
            self.send(self.command if self.active else (0., 0., 0.))
            report = self.receive(now + ACK_TIMEOUT)
        except (OSError, serial.SerialException) as exc:
            self.trip(str(exc))
            raise
        self.last_ack = time.monotonic()
        expected = 'RUNNING' if self.active else 'READY'
        if report.state != expected or report.bad_wheels:
            self.trip(f'下位机状态 {report.state} 异常轮 {report.bad_wheels}')
        self.ready = not self.error
        return report


def open_port(path):
    return serial.Serial(path, baudrate=115200, timeout=.001, write_timeout=.01,
                         exclusive=True, xonxoff=False, rtscts=False, dsrdtr=False)


def main():
    import rclpy
    from geometry_msgs.msg import Twist
    from std_msgs.msg import String

    path = os.environ.get('BR_SERIAL_PORT', '')
    drive = os.environ.get('BR_SERIAL_MODE') == 'drive'
    if not path.startswith('/dev/'):
        raise SystemExit('请在 settings.local.sh 指定 BR_SERIAL_PORT=/dev/serial/by-id/...')
    if drive and input('确认下位机已验证、车轮架空、遥控可接管，输入 ARM > ') != 'ARM':
        raise SystemExit('未授权行走')
    rclpy.init()
    node = rclpy.create_node('br_usart2')
    pub = node.create_publisher(String, '/br/serial/status', 1)
    topic = '/br/serial/cmd_vel'
    try:
        with open_port(path) as port:
            port.reset_input_buffer()
            link = Session(port, drive)
            def command(msg, info):
                if node.count_publishers(topic) != 1:
                    link.trip('速度发布者数量异常')
                    return
                age = (time.time_ns() - info['source_timestamp']) / 1e9
                link.update((msg.linear.x, msg.linear.y, msg.angular.z), age)

            def tick():
                status = link.cycle()
                pub.publish(String(data=json.dumps(dict(asdict(status), fault=link.error,
                                                       drive=drive, mechanism=link.mechanism), ensure_ascii=False)))
                if link.error:
                    raise RuntimeError(link.error)

            try:
                tick()
                node.get_logger().info(f'USART2 READY {path} drive={drive}')
                if drive:
                    node.create_subscription(Twist, topic, command, 1)
                node.create_timer(.020, tick)
                rclpy.spin(node)
            except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
                pass
            finally:
                try:
                    link.send()
                except (OSError, serial.SerialException) as exc:
                    print(f'失能帧发送失败，依赖下位机看门狗: {exc}')
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
