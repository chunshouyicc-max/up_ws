"""Proposed UDP transport. Only localhost bench sockets are opened."""

import binascii
import socket
import struct
from .mechanism import Feedback
from .wire import SYNC

JOINTS = struct.Struct("<HI10hBBH")
ACTION = struct.Struct("<HBH")
ACTIONS = {"CARRY": 0, "PREPARE": 1, "READY": 1, "PLACE": 2, "ABORT": 3, "DONE": 0}


def packet(kind, payload):
    body = bytes([len(payload), kind]) + payload
    return SYNC + body + struct.pack("<H", binascii.crc_hqx(body, 0xFFFF))


def unpack(data, kind, schema):
    if (
        len(data) != schema.size + 6
        or data[:4] != SYNC + bytes([schema.size, kind])
        or data[-2:] != struct.pack("<H", binascii.crc_hqx(data[2:-2], 0xFFFF))
    ):
        raise ValueError("UDP 长度、类型或 CRC 错误")
    return schema.unpack(data[4:-2])


def feedback(seq, tick, s):
    return packet(
        0x25, JOINTS.pack(seq, tick, *(round(v * 1000) for v in s.q), s.load, s.flags, s.ack)
    )


def action(sequence, state):
    return packet(0x24, ACTION.pack(sequence, ACTIONS[state], 100))


class Clock:
    """Only for synchronized clocks. Offset must be measured, never infer it from one UDP arrival."""

    def __init__(self, offset_s):
        self.offset = offset_s
        self.last = None

    def decode(self, data, now):
        seq, tick, *values = unpack(data, 0x25, JOINTS)
        if self.last is not None:
            prev, ms, full = self.last
            delta = (tick - ms) % 2**32
            if not 0 < (seq - prev) % 65536 < 32768 or not 0 < delta <= 100:
                raise ValueError("旧帧、时钟跳变或反馈断流")
            full += delta
        else:
            full = tick
        stamp = self.offset + full * 0.001
        if not -0.002 <= now - stamp <= 0.045:
            raise ValueError("时钟未对齐或数据过期")
        self.last = seq, tick, full
        return Feedback(stamp, tuple(v * 0.001 for v in values[:10]), *values[10:])


def loop_pair():
    a, b = [socket.socket(socket.AF_INET, socket.SOCK_DGRAM) for _ in range(2)]
    for sock in (a, b):
        sock.settimeout(0.2)
        sock.bind(("127.0.0.1", 0))
    a.connect(b.getsockname())
    b.connect(a.getsockname())
    return a, b


def main():
    """Loopback-only W5500 endpoint for a firmware simulator with a synchronized clock."""
    import json, time, os, math
    from dataclasses import asdict
    import rclpy
    from std_msgs.msg import String
    from geometry_msgs.msg import Twist
    from .wire import frame
    from .drive_link import Status

    if os.getenv("ROS_AUTOMATIC_DISCOVERY_RANGE") != "LOCALHOST":
        raise SystemExit("只允许本机离线联调")
    clock = Clock(float(os.environ["BR_MCU_EPOCH"]))
    rclpy.init()
    n = rclpy.create_node("br_udp_loopback")
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind(("127.0.0.1", int(os.getenv("BR_UDP_LOCAL", "17240"))))
    sock.connect(("127.0.0.1", int(os.getenv("BR_UDP_BOARD", "17241"))))
    sock.setblocking(False)
    pub = n.create_publisher(String, "/br/mechanism/feedback", 10)
    status = n.create_publisher(String, "/br/udp/status", 1)
    last = {}
    seq = 0

    def receive():
        for _ in range(16):
            try:
                data = sock.recv(256)
                if data[3:4] == b"\x22":
                    r = Status.decode(data)
                    if r.seq == seq:
                        status.publish(String(data=json.dumps(asdict(r))))
                        if r.state in ("RUNNING", "READY") and not r.bad_wheels:
                            last["ack"] = time.monotonic()
                        else:
                            last.clear()
                else:
                    f = clock.decode(data, time.time())
                    pub.publish(String(data=json.dumps(asdict(f))))
                    if f.flags & 0x1B != 3 or (f.load and not f.flags & 4):
                        last.clear()
                    else:
                        last["feedback"] = time.monotonic()
            except BlockingIOError:
                break
            except (OSError, ValueError) as exc:
                last.clear()
                n.get_logger().warn(str(exc), throttle_duration_sec=1.0)

    def send():
        nonlocal seq
        seq = (seq + 1) & 65535
        good = all(
            time.monotonic() - last.get(k, -1.0) < 0.10
            for k in ("ack", "feedback", "motion", "request")
        )
        state = last.get("state", "ABORT") if good else "ABORT"
        move = state in ("PREPARE", "READY", "CARRY")
        try:
            sock.send(frame(seq, *(last["v"] if move else (0.0, 0.0, 0.0)), enabled=move))
            sock.send(action(seq, state))
        except (ValueError, OSError):
            last.clear()

    def cmd(msg):
        values = (msg.linear.x, msg.linear.y, msg.angular.z)
        if not all(
            math.isfinite(v) and abs(v) <= limit for v, limit in zip(values, (1.2, 1.2, 2.0))
        ):
            last.clear()
            return
        last.update(motion=time.monotonic(), v=values)

    def request(msg):
        if msg.data in ACTIONS:
            last.update(request=time.monotonic(), state=msg.data)
        else:
            last.clear()

    n.create_subscription(Twist, "/br/preview/cmd_vel", cmd, 1)
    n.create_subscription(String, "/br/mechanism/request_preview", request, 1)
    n.create_timer(0.002, receive)
    n.create_timer(0.020, send)
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        sock.close()
        n.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
