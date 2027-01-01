"""Exercise the actual ROS/UDP endpoint with a simulated MCU."""

import os, sys, time, socket, signal, subprocess
import rclpy
from geometry_msgs.msg import Twist
from std_msgs.msg import String
from br_bringup.w5500 import packet, feedback, unpack, ACTION
from br_bringup.mechanism import Feedback
from br_bringup.wire import PAYLOAD
from br_bringup.drive_link import REPORT


def run():
    assert (
        os.environ["ROS_AUTOMATIC_DISCOVERY_RANGE"] == "LOCALHOST"
        and int(os.environ["ROS_DOMAIN_ID"]) >= 100
    )
    rclpy.init()
    n = rclpy.create_node("br_fake_board")
    velocity = n.create_publisher(Twist, "/br/preview/cmd_vel", 1)
    action = n.create_publisher(String, "/br/mechanism/request_preview", 1)
    reports = []
    n.create_subscription(String, "/br/mechanism/feedback", reports.append, 5)
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind(("127.0.0.1", 0))
    sock.settimeout(5)
    epoch = time.time()
    proc = subprocess.Popen(
        [sys.executable, "-m", "br_bringup.w5500"],
        env=dict(
            os.environ,
            BR_MCU_EPOCH=str(epoch),
            BR_UDP_BOARD=str(sock.getsockname()[1]),
            BR_UDP_LOCAL="0",
        ),
        start_new_session=True,
    )
    try:
        moves = []
        for i in range(75):
            data, host = sock.recvfrom(100)
            seq, x, y, w, enable, ttl = unpack(data, 33, PAYLOAD)
            cmd, _ = sock.recvfrom(100)
            number, code, age = unpack(cmd, 36, ACTION)
            assert seq == number and code in (1, 3)
            moves.append((x, code))
            if i < 55:
                sock.sendto(
                    packet(34, REPORT.pack(seq, 1 if not enable else 2, 0, 0, *([0] * 11))), host
                )
                s = Feedback(0, (0.0,) * 5 + (-0.201, 0.0, 0.0, 0.2, 0.4), 1, 7, 0)
                sock.sendto(feedback(i, int((time.time() - epoch) * 1000), s), host)
            v = Twist()
            v.linear.x = 0.12
            velocity.publish(v)
            action.publish(String(data="PREPARE"))
            rclpy.spin_once(n, timeout_sec=0.004)
        assert (120, 1) in moves and moves[-1] == (0, 3) and reports
        print("PASS UDP node, ACK, ROS telemetry and lost ACK stop", len(reports))
    finally:
        proc.send_signal(signal.SIGINT)
        proc.wait(timeout=6)
        sock.close()
        n.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    run()
