"""Localhost MCU simulator + ROS observer. No motors, devices or network peers."""

import json, os, signal, subprocess, sys, tempfile, time
from dataclasses import asdict
from pathlib import Path
import yaml
import numpy as np
import rclpy
from std_msgs.msg import String
from livox_ros_driver2.msg import CustomPoint, CustomMsg
from br_bringup.w5500 import Clock, loop_pair, feedback, action, unpack, ACTION
from br_bringup.wire import frame, Receiver
from br_bringup.mechanism import Feedback, geometry, tf
from br_bringup.geometry import pose


def config(root):
    c = yaml.safe_load((root / "field/mechanism.yaml").read_text())
    c.update(
        calibrated=True,
        sensor_carriage="lifted",
        link_reference=[0.0, 0.28, 0.40],
        wrist_at_low=[[0.12, 0, 0.318], [0.31, 0, 0.318], [0.45, 0, 0.318]],
        flip_sign=1,
        sky_center_from_flip=[0.45, 0.0, 0.0],
        rear_payload_centers=[[0, 0, 0], [0, 0, 0.2]],
        earth_size=[0.2] * 3,
        padding=0.006,
        max_skew=0.008,
        prepare_seconds=2.0,
        transport_vmax=0.3,
        transport_wmax=0.25,
        settled_speed=0.01,
        settled_wz=0.02,
        headroom_required=1.5,
    )
    return c


def run(root):
    cfg = config(root)
    base = yaml.safe_load((root / "field/robot.yaml").read_text())
    bl = pose(base["base_from_lidar"])
    with tempfile.TemporaryDirectory() as tmp:
        folder = Path(tmp) / "field"
        folder.mkdir()
        (folder / "mechanism.yaml").write_text(yaml.safe_dump(cfg))
        (folder / "robot.yaml").write_text(yaml.safe_dump(base))
        rclpy.init()
        n = rclpy.create_node("br_bench")

        def now():
            return n.get_clock().now().nanoseconds * 1e-9

        joints = n.create_publisher(String, "/br/mechanism/feedback", 10)
        nav = n.create_publisher(String, "/br/mechanism/progress", 1)
        lidar = n.create_publisher(CustomMsg, "/livox/lidar", 1)
        states = []
        clouds = {k: [] for k in ["filtered", "self", "uncertain", "lio_input"]}
        for key, items in clouds.items():
            n.create_subscription(CustomMsg, "/br/lidar/" + key, items.append, 2)
        n.create_subscription(
            String, "/br/mechanism/request_preview", lambda m: states.append(m.data), 10
        )
        proc = subprocess.Popen(
            [sys.executable, "-m", "br_bringup.mechanism_node"],
            env=dict(os.environ, UP_WS=tmp),
            start_new_session=True,
        )

        def spin(sec):
            until = time.monotonic() + sec
            while time.monotonic() < until:
                rclpy.spin_once(n, timeout_sec=0.001)

        host, board = loop_pair()
        try:
            deadline = now() + 8
            while not min(
                joints.get_subscription_count(),
                nav.get_subscription_count(),
                lidar.get_subscription_count(),
            ):
                assert proc.poll() is None and now() < deadline
                spin(0.01)
            spin(0.25)
            clock = Clock(now() - 0.005)
            rx = Receiver()
            pending = None
            for i in range(105):
                t = now()
                tick = round((t - clock.offset) * 1000) - 4
                move = i < 70
                ack = 2 if "PLACE" in states else 1 if i >= 50 else 0
                flags = 7 + (32 if ack else 0) + (128 if not move else 0) + (64 if ack == 2 else 0)
                q = (0.0,) * 4 + (0.12 * min(1, i / 50), -0.201, 0.0, 0.0, 0.2, 0.40)
                s = Feedback(t, q, int(ack != 2), flags, ack)
                board.send(feedback(i, tick, s))
                decoded = clock.decode(host.recv(128), now())
                v = 0.16 if move else 0.0
                host.send(frame(i, v, enabled=move))
                rx.feed(board.recv(128), t)
                assert rx.current(t) == (round(v * 1000), 0, 0)
                nav.publish(
                    String(
                        data=json.dumps(
                            dict(
                                stamp=t,
                                velocity=[v, 0.0, 0.0],
                                eta=1.5,
                                flat=True,
                                clear=True,
                                headroom=1.8,
                                arrived=not move,
                                aligned=not move,
                            )
                        )
                    )
                )
                joints.publish(String(data=json.dumps(asdict(decoded))))
                if i == 20:
                    center = geometry(cfg, decoded)[0]["sky_center"][:3, 3]
                    points = [
                        CustomPoint(x=float(x), y=float(y), z=float(z))
                        for x, y, z in [(np.linalg.inv(bl) @ np.r_[center, 1])[:3], [1.0, 1.0, 1.0]]
                    ]
                    msg = CustomMsg(point_num=2, points=points)
                    msg.header.stamp = rclpy.time.Time(
                        nanoseconds=round(decoded.stamp * 1e9) + 1000
                    ).to_msg()
                    lidar.publish(msg)
                spin(0.019)
                if states:
                    host.send(action(i, states[-1]))
                    seq, op, ttl = unpack(board.recv(128), 0x24, ACTION)
                    assert seq == i and ttl == 100 and op != 3
                    if move:
                        assert op != 2
            assert all(k in states for k in ["PREPARE", "READY", "PLACE", "DONE"]), states
            assert (
                clouds["filtered"][-1].point_num == 1 and clouds["filtered"][-1].points[0].x == 1.0
            )
            assert clouds["self"][-1].point_num == 1
            incoming = clouds["lio_input"][-1]
            assert incoming.point_num == 2 and incoming.points[0].tag & 0x30 == 0x30
            assert not incoming.points[1].tag & 0x30
            spin(0.16)
            assert states[-1] == "ABORT"
            print(
                "PASS 105 UDP/ROS cycles, parallel prepare, stopped release, self/world split, dropout abort"
            )
        finally:
            host.close()
            board.close()
            proc.send_signal(signal.SIGINT)
            proc.wait(timeout=6)
            n.destroy_node()
            rclpy.shutdown()


if __name__ == "__main__":
    assert (
        os.environ["ROS_AUTOMATIC_DISCOVERY_RANGE"] == "LOCALHOST"
        and int(os.environ["ROS_DOMAIN_ID"]) >= 100
    )
    run(Path(os.environ["UP_WS"]))
