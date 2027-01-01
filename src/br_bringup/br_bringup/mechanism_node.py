"""Shadow-only BR mechanism observer. No serial or physical motor output."""

from collections import deque
import json
import signal
from rclpy.signals import SignalHandlerOptions
import os
from pathlib import Path
import time

import numpy as np
import yaml
import rclpy
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from std_msgs.msg import String
from geometry_msgs.msg import TransformStamped
from scipy.spatial.transform import Rotation
from tf2_ros import TransformBroadcaster
from livox_ros_driver2.msg import CustomMsg

from .geometry import pose
from .mechanism import Feedback, History, Placement, geometry, footprint


def main():
    root = Path(os.environ["UP_WS"])
    cfg = yaml.safe_load((root / "field/mechanism.yaml").read_text())
    bl = pose(yaml.safe_load((root / "field/robot.yaml").read_text())["base_from_lidar"])
    color = None
    if os.getenv("BR_COLOR_CALIB"):
        calibration = json.loads((root / os.environ["BR_COLOR_CALIB"]).read_text())
        if calibration.get("passed") is not True:
            raise ValueError("彩色外参未通过")
        color = np.asarray(calibration["base_from_color_optical"])
    history = History(cfg)
    task = Placement(cfg)
    # Stop between callbacks: interrupting conversion of a large CustomMsg
    # inside the Python binding can otherwise raise a conversion exception.
    stopping = False

    def request_stop(*_):
        nonlocal stopping
        stopping = True

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGINT, request_stop)
    signal.signal(signal.SIGTERM, request_stop)
    n = rclpy.create_node("br_mechanism_shadow")
    if os.getenv("BR_REPLAY_CLOCK") == "1":
        n.set_parameters([rclpy.parameter.Parameter("use_sim_time", value=True)])
    tx = TransformBroadcaster(n)
    status = n.create_publisher(String, "/br/mechanism/status", 1)
    plan = n.create_publisher(String, "/br/mechanism/request_preview", 1)
    aligned = n.create_publisher(CustomMsg, "/br/lidar/lio_input", 2)
    kept = n.create_publisher(CustomMsg, "/br/lidar/filtered", 2)
    own = n.create_publisher(CustomMsg, "/br/lidar/self", 2)
    uncertain = n.create_publisher(CustomMsg, "/br/lidar/uncertain", 2)
    pending = deque()
    nav = None
    last_rx = None

    def now():
        return n.get_clock().now().nanoseconds * 1e-9

    def abort(reason):
        task.state = "ABORT"
        plan.publish(String(data="ABORT"))
        n.get_logger().error(str(reason), throttle_duration_sec=1.0)

    def progress(msg):
        nonlocal nav
        try:
            data = json.loads(msg.data)
            if any(type(data[k]) is not bool for k in ("flat", "clear", "arrived", "aligned")):
                raise ValueError("导航许可非法")
            if (
                len(data["velocity"]) != 3
                or not np.isfinite(
                    [data["stamp"], data["eta"], data["headroom"], *data["velocity"]]
                ).all()
            ):
                raise ValueError("导航输入非法")
            nav = data
        except (KeyError, ValueError, TypeError) as exc:
            nav = None
            abort(exc)

    def joints(msg):
        nonlocal last_rx
        try:
            s = Feedback(**json.loads(msg.data))
            if not 0 <= now() - s.stamp < 0.1:
                raise ValueError("反馈过期")
            history.push(s)
            frames, boxes = geometry(cfg, s)
            last_rx = time.monotonic()
            transforms = []
            for name, m in frames.items():
                t = TransformStamped()
                t.header.stamp = Time(nanoseconds=round(s.stamp * 1e9)).to_msg()
                t.header.frame_id = "br_model/base_link"
                t.child_frame_id = "br_model/" + name
                v, q = t.transform.translation, t.transform.rotation
                v.x, v.y, v.z = m[:3, 3].tolist()
                q.x, q.y, q.z, q.w = Rotation.from_matrix(m[:3, :3]).as_quat().tolist()
                transforms.append(t)
            for name, ext in [("livox_frame", bl), ("color_optical", color)]:
                if ext is None:
                    continue
                m = frames["chassis"] @ ext if cfg["sensor_carriage"] == "lifted" else ext
                t = TransformStamped()
                t.header.stamp = transforms[0].header.stamp
                t.header.frame_id = "br_model/base_link"
                t.child_frame_id = "br_model/" + name
                v, q = t.transform.translation, t.transform.rotation
                v.x, v.y, v.z = m[:3, 3].tolist()
                q.x, q.y, q.z, q.w = Rotation.from_matrix(m[:3, :3]).as_quat().tolist()
                transforms.append(t)
            tx.sendTransform(transforms)
            status.publish(
                String(data=json.dumps(dict(stamp=s.stamp, footprint=footprint(boxes).tolist())))
            )
            if nav and 0 <= now() - nav["stamp"] <= 0.10:
                task.tick(
                    now(),
                    s,
                    nav["velocity"],
                    nav["eta"],
                    nav["flat"],
                    nav["clear"],
                    nav["headroom"],
                    nav["arrived"],
                    nav["aligned"],
                )
                plan.publish(String(data=task.state))
            elif task.state in ("PREPARE", "READY", "PLACE"):
                abort("导航许可过期")
        except (TypeError, ValueError, KeyError) as exc:
            history.buffer.clear()
            abort(exc)

    def cloud(msg):
        if len(pending) >= 3:
            uncertain.publish(pending.popleft()[1])
            abort("点云队列溢出")
        pending.append((time.monotonic(), msg))

    def tick():
        if last_rx is not None and time.monotonic() - last_rx > 0.10:
            history.buffer.clear()
            abort("反馈断流")
        if not pending:
            return
        queued, msg = pending[0]
        stamp = Time.from_msg(msg.header.stamp).nanoseconds * 1e-9
        try:
            if len(msg.points) != msg.point_num or not msg.point_num:
                raise ValueError("点云长度")
            offsets = np.fromiter((p.offset_time for p in msg.points), dtype=np.int64)
            if not history.buffer or history.buffer[-1].stamp < stamp + offsets.max() * 1e-9:
                if time.monotonic() - queued < 0.09:
                    return
                raise ValueError("点云未被反馈覆盖")
            xyz = np.array([(p.x, p.y, p.z) for p in msg.points])
            labels = history.classify(xyz, offsets, stamp, bl)
            for label, pub in ((0, kept), (1, own)):
                points = [msg.points[i] for i in np.flatnonzero(labels == label)]
                if points:
                    pub.publish(
                        CustomMsg(
                            header=msg.header,
                            timebase=msg.timebase,
                            lidar_id=msg.lidar_id,
                            rsvd=msg.rsvd,
                            point_num=len(points),
                            points=points,
                        )
                    )
            # Preserve original offsets and stride for FAST-LIO2. All three
            # livox2PCL branches reject tag bits 0x30; never modify the raw bag.
            if np.any(labels == 0):
                for i in np.flatnonzero(labels):
                    msg.points[i].tag |= 0x30
                aligned.publish(msg)
            else:
                abort("无外部观测")
        except ValueError as exc:
            uncertain.publish(msg)
            abort(exc)
        pending.popleft()

    n.create_subscription(String, "/br/mechanism/feedback", joints, 10)
    n.create_subscription(String, "/br/mechanism/progress", progress, 1)
    n.create_subscription(CustomMsg, "/livox/lidar", cloud, qos_profile_sensor_data)
    n.create_timer(0.01, tick)
    try:
        while not stopping and rclpy.ok():
            rclpy.spin_once(n, timeout_sec=0.05)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        n.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
