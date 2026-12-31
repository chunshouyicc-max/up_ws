"""ROS -> PTY -> C bench (optional BR-main) or standalone reference board."""
import os
import sys
import subprocess
import select
import tempfile
import time
from pathlib import Path

import rclpy
from geometry_msgs.msg import Twist
from std_msgs.msg import String
from br_bringup.uart_test import reply
from br_bringup.wire import Receiver, SIZE


def run(board):
    rclpy.init()
    node = rclpy.create_node('uart_bench')
    pub = node.create_publisher(Twist, '/br/serial/cmd_vel', 1)
    preview = node.create_publisher(Twist, '/br/preview/cmd_vel', 1)
    reports = []
    node.create_subscription(String, '/br/serial/status', lambda msg: reports.append(msg.data), 10)
    master, slave = os.openpty()
    proc = subprocess.Popen([sys.executable, '-m', 'br_bringup.uart'],
                            env=dict(os.environ, BR_SERIAL_PORT=os.ttyname(slave), BR_SERIAL_MODE='drive'),
                            stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
    proc.stdin.write(b'ARM\n')
    proc.stdin.flush()
    rx = Receiver()
    buf = bytearray()
    sent = False
    moving = 0
    stopped = False
    msg = Twist()
    msg.linear.x, msg.linear.y, msg.angular.z = .25, -.1, .2
    start = time.monotonic()
    try:
        while proc.poll() is None and time.monotonic()-start < 8:
            rclpy.spin_once(node, timeout_sec=0)
            if not select.select([master], [], [], .01)[0]:
                continue
            buf.extend(os.read(master, 512))
            while len(buf) >= SIZE:
                packet = bytes(buf[:SIZE])
                del buf[:SIZE]
                now = time.monotonic()
                rx.feed(packet, now)
                v = rx.current(now)
                if any(v):
                    assert sent and v == (250, -100, 200)
                    moving += 1
                elif moving:
                    stopped = True
                if board:
                    board.feed(packet)
                    board.tick(20)
                    ack = board.report()
                else:
                    ack = reply(rx.seq, 2 if any(v) else 1)
                os.write(master, ack)
                preview.publish(msg)
                if reports and pub.get_subscription_count() and rx.seq > 10 and moving < 5:
                    sent = True
                    pub.publish(msg)
    finally:
        if proc.poll() is None:
            proc.kill()
        output = proc.communicate()[0].decode()
        os.close(master)
        os.close(slave)
        node.destroy_node()
        rclpy.shutdown()
    assert stopped and moving >= 5 and '导航速度断流' in output, (output, moving, reports[-1:])
    assert any('RUNNING' in s for s in reports)
    print('PASS ROS2 -> USART2 PTY ->', 'C simulated CAN' if board else 'reference',
          '-> ROS2, preview isolated, command timeout latched', moving)


if __name__ == '__main__':
    assert os.environ.get('ROS_AUTOMATIC_DISCOVERY_RANGE') == 'LOCALHOST'
    if '--c' in sys.argv:
        sys.argv.remove('--c')
        sys.path.insert(0, str(Path(os.getenv('BR_FIRMWARE', '~/br_ws/BR-main')).expanduser()/'Test/Mecanum'))
        from loopback import Board
        with tempfile.TemporaryDirectory() as tmp:
            run(Board(Path(tmp), 'uart'))
    else:
        run(None)
