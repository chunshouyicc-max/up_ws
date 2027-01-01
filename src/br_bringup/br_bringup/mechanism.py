"""BR mechanism chain. SI units, base_link +X forward, +Y left, +Z up."""

from collections import deque
from dataclasses import dataclass
import math

import numpy as np
from scipy.spatial.transform import Rotation


def tf(t, rpy=(0.0, 0.0, 0.0)):
    m = np.eye(4)
    m[:3, :3] = Rotation.from_euler("xyz", rpy).as_matrix()
    m[:3, 3] = t
    return m


@dataclass(frozen=True)
class Feedback:
    stamp: float
    # FL FR RL RR, lift, extension, wrist joint, flip joint, front and rear gaps
    q: tuple
    load: int  # 0 empty 1 sky 2 earth
    flags: int  # homed, permitted, grip confirmed, climb, fault, prepared, placed, stationary
    ack: int

    def validate(self, c):
        if len(self.q) != 10 or not np.isfinite([self.stamp, *self.q]).all():
            raise ValueError("位置数据无效")
        if self.flags & 0x1B != 3 or self.load not in (0, 1, 2) or self.load and not self.flags & 4:
            raise ValueError("未回零、未授权、接管、故障或载荷未确认")
        h = self.q[:4]
        l, x, _, _, g, b = self.q[4:]
        if not (
            0 <= min(h) <= max(h) <= c["chassis_travel"]
            and max(h) - min(h) <= c["max_skew"]
            and 0 <= l <= c["lift_travel"] + 0.001
            and c["extension_range"][0] <= x <= 0
            and c["gap_range"][0] <= g <= c["gap_range"][1]
            and 0 <= b <= 1
        ):
            raise ValueError("升降不同步或关节越界")


def validate_config(c):
    if c["calibrated"] is not True or c["sensor_carriage"] not in ("fixed", "lifted"):
        raise ValueError("实测外参和升降关系未核验")
    if any(v is None for v in c.values()) or c["flip_sign"] not in (-1, 1):
        raise ValueError("实测参数未填写")
    for key in (
        "max_skew",
        "prepare_seconds",
        "transport_vmax",
        "transport_wmax",
        "settled_speed",
        "settled_wz",
        "headroom_required",
        "padding",
    ):
        if not math.isfinite(c[key]) or c[key] <= 0:
            raise ValueError(key)
    stops = [c[k] for k in ("carry_extension", "pick_extension", "place_extension")]
    anchors = np.asarray(c["wrist_at_low"], float)
    if (
        anchors.shape != (3, 3)
        or not np.isfinite(anchors).all()
        or not np.all(np.diff(stops) > 0)
        or not np.all(np.diff(anchors[:, 0]) > 0)
    ):
        raise ValueError("按运输、拾取、前止挡填写实测腕轴坐标")
    for field, shape in [
        ("sky_center_from_flip", (3,)),
        ("link_reference", (3,)),
        ("earth_size", (3,)),
        ("rear_payload_centers", (2, 3)),
    ]:
        values = np.asarray(c[field], float)
        if values.shape != shape or not np.isfinite(values).all():
            raise ValueError(field)
    for size in [
        c["earth_size"],
        c["jaw_size"],
        c["rear_plate_size"],
        *[v[1] for v in c["fixed_boxes"]],
    ]:
        values = np.asarray(size, float)
        if values.shape != (3,) or not ((values > 0) & (values < 1.0)).all():
            raise ValueError("实体尺寸无效")
    if c["padding"] > 0.025 or len(c["rear_payload_centers"]) != 2:
        raise ValueError("检查膨胀量和后爪载荷")


def geometry(c, state):
    state.validate(c)
    fl, fr, rl, rr, l, x, w, f, g, b = state.q
    roll = math.atan2(fl + rl - fr - rr, 2 * c["track"])
    pitch = math.atan2(rl + rr - fl - fr, 2 * c["wheelbase"])
    carriage = tf([0, 0, (fl + fr + rl + rr) / 4], [roll, pitch, 0])
    wc, gc, bc = c["link_reference"]
    stops = [c[key] for key in ("carry_extension", "pick_extension", "place_extension")]
    if x < stops[0] - c["extension_tol"] or x > stops[-1] + c["extension_tol"]:
        raise ValueError("伸缩值超出已测区间")
    xyz = np.array([np.interp(x, stops, row) for row in np.asarray(c["wrist_at_low"]).T])
    xyz[2] += l
    wrist = carriage @ tf(xyz, [0, w - wc, 0])
    flip = wrist @ tf(c["flip_cad"], [0, c["flip_sign"] * f, 0])
    frames = {
        "chassis": carriage,
        "sky_wrist": wrist,
        "sky_flip": flip,
        "sky_center": flip @ tf(c["sky_center_from_flip"]),
        "rear": carriage @ tf([c["rear_plate_cad"][0], 0, c["rear_plate_cad"][2]]),
    }
    boxes = [(carriage @ tf(center), size) for center, size in c["fixed_boxes"]]
    for sign, side in [(1, "left"), (-1, "right")]:
        u, v, z = c["jaw_center_cad"]
        jaw = wrist @ tf([u, sign * (v + (g - gc) / 2), z])
        rear = frames["rear"] @ tf([0, sign * (c["rear_plate_cad"][1] + (b - bc) / 2), 0])
        frames["sky_" + side] = jaw
        frames["earth_" + side] = rear
        boxes.extend([(jaw, c["jaw_size"]), (rear, c["rear_plate_size"])])
    if state.load == 1:
        boxes.append((frames["sky_center"], [c["sky_side"]] * 3))
    elif state.load == 2:
        for i, offset in enumerate(c["rear_payload_centers"]):
            m = frames["rear"] @ tf(offset)
            frames["earth_cube_" + str(i)] = m
            boxes.append((m, c["earth_size"]))
    return frames, boxes


def footprint(boxes):
    extent = np.array([0.35] * 4)
    for m, size in boxes:
        radius = abs(m[:3, :3]) @ (np.asarray(size) / 2)
        x, y = m[:2, 3]
        extent = np.maximum(extent, [x + radius[0], -x + radius[0], y + radius[1], -y + radius[1]])
    return extent


class History:
    def __init__(self, c):
        validate_config(c)
        self.c = c
        self.buffer = deque(maxlen=64)

    def push(self, s):
        try:
            s.validate(self.c)
            if self.buffer and s.stamp <= self.buffer[-1].stamp:
                raise ValueError("反馈时钟回退")
        except ValueError:
            self.buffer.clear()
            raise
        self.buffer.append(s)

    def at(self, t):
        for a, b in zip(self.buffer, list(self.buffer)[1:]):
            if a.stamp <= t <= b.stamp and b.stamp - a.stamp <= 0.045 and a.load == b.load:
                q = np.asarray(a.q) + (np.subtract(b.q, a.q)) * (
                    (t - a.stamp) / (b.stamp - a.stamp)
                )
                return Feedback(t, tuple(q), a.load, a.flags, a.ack)
        raise ValueError("缺少插值区间或夹持状态切换")

    def classify(self, xyz, offset_ns, stamp, base0_lidar):
        # 5 ms buckets. A masked ray provides no free-space evidence behind it.
        labels = np.zeros(len(xyz), dtype=np.uint8)
        if not len(xyz) or not np.isfinite(xyz).all():
            raise ValueError("点云无效")
        self.at(stamp + offset_ns.min() * 1e-9)
        self.at(stamp + offset_ns.max() * 1e-9)
        if offset_ns.max() > 200000000:
            raise ValueError("异常扫描时长")
        for a, b in zip(self.buffer, list(self.buffer)[1:]):
            if (
                b.stamp > stamp + offset_ns.min() * 1e-9
                and a.stamp < stamp + offset_ns.max() * 1e-9
            ):
                if a.load != b.load or b.stamp - a.stamp > 0.045:
                    raise ValueError("本帧跨越夹持切换或反馈缺失")
        groups = offset_ns // 5000000
        for group in np.unique(groups):
            idx = np.flatnonzero(groups == group)
            s = self.at(stamp + np.mean(offset_ns[idx]) * 1e-9)
            frames, boxes = geometry(self.c, s)
            bl = base0_lidar
            if self.c["sensor_carriage"] == "lifted":
                bl = frames["chassis"] @ bl
            for m, size in boxes:
                local = np.linalg.inv(m) @ bl
                pts = xyz[idx] @ local[:3, :3].T + local[:3, 3]
                hit = (abs(pts) <= np.asarray(size) * 0.5 + self.c["padding"]).all(axis=1)
                labels[idx[hit]] = 1
        return labels


class Placement:
    """Request IDs persist until feedback acknowledges completion. Abort is latched."""

    def __init__(self, c):
        validate_config(c)
        self.cfg = c
        self.state = "CARRY"
        self.since = None
        self.quiet = None

    def tick(self, now, s, velocity, eta, flat, clear, headroom, arrived, aligned):
        if self.state in ("DONE", "ABORT"):
            return self.state
        c = self.cfg
        try:
            s.validate(c)
            if (
                not np.isfinite([now, eta, headroom, *velocity]).all()
                or not 0 <= now - s.stamp <= 0.10
            ):
                raise ValueError("时效")
            if self.state in ("CARRY", "PREPARE", "READY") and max(s.q[:4]) > c["max_skew"]:
                raise ValueError("移动时禁止整车升降")
            if self.state not in ("DONE", "PLACE") and s.load != 1:
                raise ValueError("失去夹持")
            if (
                self.state in ("CARRY", "PREPARE", "READY")
                and abs(s.q[5] - c["carry_extension"]) > c["extension_tol"]
            ):
                raise ValueError("前伸未收回")
            speed = math.hypot(*velocity[:2])
            allowed = (
                flat
                and clear
                and headroom >= c["headroom_required"]
                and speed <= c["transport_vmax"]
                and abs(velocity[2]) <= c["transport_wmax"]
            )
            stopped = (
                bool(s.flags & 128)
                and speed <= c["settled_speed"]
                and abs(velocity[2]) <= c["settled_wz"]
            )
            if self.state == "CARRY" and allowed and 0 <= eta <= c["prepare_seconds"]:
                self.state = "PREPARE"
                self.since = now
            if self.state in ("PREPARE", "READY", "PLACE"):
                if not allowed or now - self.since > 2 * c["prepare_seconds"] + 5:
                    raise ValueError("越界或超时")
            if self.state == "READY" and not (s.ack == 1 and s.flags & 32):
                raise ValueError("预抬升许可丢失")
            if self.state == "PREPARE" and s.ack == 1 and s.flags & 32:
                self.state = "READY"
            if self.state == "READY":
                if not (arrived and aligned and stopped and s.flags & 32):
                    self.quiet = None
                elif self.quiet is None:
                    self.quiet = now
                elif s.stamp - self.quiet >= 0.2:
                    self.state = "PLACE"
                    self.since = now
            if self.state == "PLACE":
                if not (arrived and aligned and stopped):
                    raise ValueError("放置中失去停车条件")
                if s.ack == 2 and s.flags & 64 and s.load == 0:
                    self.state = "DONE"
        except ValueError:
            self.state = "ABORT"
        return self.state
