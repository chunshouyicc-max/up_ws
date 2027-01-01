"""Offline, site-specific field registration and conservative support grids."""

import math
import numpy as np
from scipy.ndimage import distance_transform_edt
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation


from multi_robot_navigation.core.arena import Level, Footprint
from .geometry import pose, xyzrpy

CELL = 0.025
HALF = 240
SIZE = HALF * 2 + 1
HEADROOM = 1.50  # conservative empty-chassis preview envelope, m
LEVELS = ("ground", "l1", "l2")


def require(condition, message):
    if not condition:
        raise ValueError(message)


def yaw(t):
    return math.atan2(t[1, 0], t[0, 0])


def rotate(xy, angle):
    c, s = math.cos(angle), math.sin(angle)
    return xy @ np.array([[c, s], [-s, c]])


def planar(t):
    return [*t[:3, 3].tolist(), yaw(t)]


def track(file, body_from_base):
    matrices = []
    for line in file.read_text().splitlines():
        name, *fields = line.split()
        require(name == f"{len(matrices)}.pcd", "poses.txt 关键帧编号不连续")
        x, y, z, w, i, j, k = map(float, fields)
        m = np.eye(4)
        m[:3, 3] = x, y, z
        m[:3, :3] = Rotation.from_quat([i, j, k, w]).as_matrix()
        matrices.append(m @ body_from_base)
    require(len(matrices) > 1 and np.isfinite(matrices).all(), "关键帧不足或异常")
    return np.array(matrices)


def align(cloud, marks, model, team, prior, tolerance):
    """Fit three vertical L2 faces. Hold out south face and top height."""
    start = marks[team + "_ground1"]
    z0 = start[2, 3]
    z1, z2 = model["l1"]["z"], model["l2"]["z"]
    lo, _, hi, _ = model["l2"]["bounds"]
    require(hi == -lo and 0 < tolerance <= 0.05, "检查 L2 模型或误差限")
    wall = cloud[(cloud[:, 2] > z0 + z1 + 0.045) & (cloud[:, 2] < z0 + z2 - 0.045), :2]
    require(len(wall) >= 120, "L2 立面点不足")
    wall = np.unique(np.round(wall / 0.012), axis=0) * 0.012
    sign = 1 if team == "blue" else -1
    # Vote for two pairs of opposing sides in the gravity-aligned map.
    bins = np.arange(-16, 16.02, 0.02)
    gap = round(2 * hi / 0.02)

    def center(v):
        hist = np.convolve(np.histogram(v, bins)[0], np.ones(5), mode="same")
        votes = np.minimum(hist[:-gap], hist[gap:])
        i = int(votes.argmax())
        return bins[i] + 0.01 + hi, votes[i]

    candidates = []
    grid = wall[:: max(1, len(wall) // 12000)]
    for deg in range(90):
        angle = math.radians(deg)
        coords = rotate(grid, angle)
        x, a = center(coords[:, 0])
        y, b = center(coords[:, 1])
        if min(a, b) < 10:
            continue
        for n in range(4):
            theta = angle + n * math.pi / 2
            tx, ty = -rotate(np.array([x, y]), n * math.pi / 2)
            xy = rotate(start[:2, 3], theta) + [tx, ty]
            if sign * xy[0] < 3 or xy[1] > -3 or max(abs(xy)) > 5.6:
                continue
            if prior is not None and np.linalg.norm(xy - np.array(prior[:2])) > 0.35:
                continue
            candidates.append((a + b, theta, tx, ty))
    require(candidates, "未找到与启动区一致的 L2 方形；检查点 1、立面、方向")
    candidates.sort(reverse=True)
    _, angle, x, y = candidates[0]

    def faces(params, width):
        xy = rotate(wall, params[0]) + params[1:]
        return [
            (
                axis,
                side,
                wall[(abs(xy[:, axis] - side) < width) & (abs(xy[:, 1 - axis]) < hi - 0.08)],
            )
            for axis, side in [(0, hi), (0, -hi), (1, hi), (1, -hi)]
        ]

    params = np.array([angle, x, y])
    for width in [0.10, 0.05, 0.035]:
        sets = faces(params, width)
        for axis, side, pts in sets:
            require(
                len(pts) >= 20 and np.ptp(rotate(pts, params[0])[:, 1 - axis]) > 1.0,
                "L2 四面覆盖不足，不自动生成标定",
            )

        def residual(p):
            return np.concatenate(
                [rotate(pts, p[0])[:, axis] + p[axis + 1] - side for axis, side, pts in sets[:3]]
            )

        params = least_squares(residual, params, loss="soft_l1", f_scale=0.008).x
    theta, tx, ty = params
    errors = [
        float(np.sqrt(np.mean((rotate(pts, theta)[:, axis] + params[axis + 1] - side) ** 2)))
        for axis, side, pts in sets
    ]
    xy = rotate(cloud[:, :2], theta) + [tx, ty]
    top = cloud[(np.max(abs(xy), axis=1) < hi - 0.1) & (abs(cloud[:, 2] - z0 - z2) < 0.1), 2]
    require(len(top) > 50, "L2 顶面高度缺少独立观测")
    dz = float(abs(np.median(top) - z0 - z2))
    fm = pose([tx, ty, -z0, 0, 0, theta])
    p = planar(fm @ start)
    require(max(errors + [dz]) <= tolerance, "L2 拟合或检查残差超限")
    require(sign * p[0] > 3 and p[1] < -3 and max(abs(np.array(p[:2]))) < 5.55, "启动格不符")
    for votes, a, u, v in candidates[1:]:
        if votes < candidates[0][0] * 0.9:
            break
        require(
            abs(math.remainder(a - theta, 2 * math.pi)) < 0.12
            and math.hypot(u - tx, v - ty) < 0.25,
            "检测到多个竞争方形，需人工标定",
        )
    if prior is not None:
        require(
            np.linalg.norm(np.subtract(p[:3], prior[:3])) <= tolerance
            and abs(math.remainder(p[3] - prior[5], 2 * math.pi)) < 0.05,
            "启动先验不一致",
        )
    return fm, dict(
        field_from_map=xyzrpy(fm),
        face_rms_m=errors,
        top_error_m=dz,
        fit_max_m=max(errors[:3]),
        check_max_m=max(errors[3], dz),
    )


def cell(xy):
    return np.rint(np.asarray(xy) / CELL).astype(int) + HALF


def raster(xy):
    hits = np.zeros((SIZE, SIZE), bool)
    ij = cell(xy)
    hits[tuple(ij[((ij >= 0) & (ij < SIZE)).all(1)].T)] = True
    return hits


def distance(mask):
    if not mask.any():
        return np.full(mask.shape, np.inf)
    return distance_transform_edt(~mask) * CELL


def layer(key, config, cloud, trace):
    model = config["model"][key]
    level = Level(key, model, config["levels"][key], config["team"])
    z = cloud[:, 2] - level.z
    near = cloud[abs(z) < 0.025]
    ij = cell(near[:, :2])
    valid = ((ij >= 0) & (ij < SIZE)).all(1)
    ij = tuple(ij[valid].T)
    counts = np.zeros((SIZE, SIZE), dtype=int)
    total = np.zeros_like(counts, dtype=float)
    squares = np.zeros_like(total)
    np.add.at(counts, ij, 1)
    np.add.at(total, ij, near[valid, 2])
    np.add.at(squares, ij, near[valid, 2] ** 2)
    height = total / np.maximum(1, counts)
    roughness = np.sqrt(np.maximum(0, squares / np.maximum(1, counts) - height**2))
    height[counts == 0] = np.nan
    support = (distance(counts > 0) <= 0.065) & (roughness < 0.018)
    # PCT-inspired slice: retain the lowest observed surface above this floor.
    # No upper return is unknown (NaN), never a measured infinite clearance.
    overhead = cloud[z > .035]
    index = cell(overhead[:, :2])
    valid = ((index >= 0) & (index < SIZE)).all(1)
    ceiling = np.full(height.shape, np.inf)
    np.minimum.at(ceiling, tuple(index[valid].T), overhead[valid, 2])
    ceiling[~np.isfinite(ceiling)] = np.nan
    headroom = ceiling - np.where(counts, height, level.z)
    solid = headroom <= HEADROOM
    coords = (np.arange(SIZE) - HALF) * CELL
    legal = level.allows(coords[:, None], coords[None, :])
    clearance = distance(~support | solid | ~legal)
    radius = Footprint(*config["footprint"]).radius
    free = clearance >= radius + 0.05
    walked = trace[abs(trace[:, 2] - level.z) < 0.07, :2]
    cost = (
        1
        + 0.35 * np.minimum(distance(raster(walked)), 1.0)
        + 0.06 / np.maximum(0.03, clearance - radius)
    )
    return dict(
        free=free,
        support=support,
        solid=solid,
        legal=legal,
        height=height,
        ceiling=ceiling,
        headroom=headroom,
        roughness=roughness,
        observed=counts > 0,
        clearance=clearance,
        cost=np.where(free, cost, np.inf).astype("f4"),
    )


def safe_line(free, a, b):
    line = np.linspace(a, b, int(np.linalg.norm(b - a) * 3) + 2)
    low, high = np.floor(line), np.ceil(line)
    for pair in (low, high, np.c_[low[:, 0], high[:, 1]], np.c_[high[:, 0], low[:, 1]]):
        if not free[tuple(pair.astype(int).T)].all():
            return False
    return True


def path(grid, start, goal):
    from skimage.graph import route_through_array

    a, b = cell([start[:2], goal[:2]])
    if not grid["free"][tuple(a)] or not grid["free"][tuple(b)]:
        return None
    try:
        route, _ = route_through_array(grid["cost"], tuple(a), tuple(b), fully_connected=False)
    except ValueError:
        return None
    line = np.asarray(route)
    selected = [0]
    while selected[-1] < len(line) - 1:
        i = selected[-1]
        j = len(line) - 1
        while j > i and not safe_line(grid["free"], line[i], line[j]):
            j -= 1
        if j == i:
            return None
        selected.append(j)
    return [
        start,
        *[
            [float(x), float(y), start[2], start[3]]
            for x, y in (line[selected[1:-1]] - HALF) * CELL
        ],
        goal,
    ]


def ramp(track_xyz, start, end, cloud, footprint):
    """Reconstruct an uphill corridor only from an uninterrupted ascent."""
    from scipy.spatial import cKDTree

    raw = np.vstack([start[:3], track_xyz, end[:3]])
    ds = np.linalg.norm(np.diff(raw[:, :2], axis=0), axis=1)
    require(ds.max() < 0.85 and np.min(np.diff(raw[:, 2])) > -0.06, "坡道轨迹断裂或发生回退")
    raw = raw[np.r_[True, ds > 0.025]]
    require(len(raw) >= 4 and np.linalg.norm(raw[-1] - end[:3]) < 0.06, "坡道关键帧不足")
    raw[-1] = end[:3]
    distance_m = np.r_[0, np.cumsum(np.linalg.norm(np.diff(raw[:, :2], axis=0), axis=1))]
    require(1.3 < distance_m[-1] < 8.0, "坡道长度异常")
    require(np.all(np.diff(distance_m) > 0.001), "坡道重复位置")
    s = np.linspace(0, distance_m[-1], math.ceil(distance_m[-1] / 0.05) + 1)
    centers = np.column_stack([np.interp(s, distance_m, v) for v in raw.T])
    angles = np.unwrap(np.arctan2(*np.gradient(centers[:, :2], axis=0).T[::-1]))
    require(np.max(abs(np.diff(angles))) < 0.18, "坡道示教急转")
    for angle, stop in [(angles[0], start), (angles[-1], end)]:
        require(
            abs(math.remainder(angle - stop[3], 2 * math.pi)) < 0.18, "坡道须正向进出，检查停车朝向"
        )
    width = max(footprint) + 0.06
    normal = np.stack([-np.sin(angles), np.cos(angles)], axis=1)
    offsets = np.linspace(-width, width, math.ceil(2 * width / 0.04) + 1)
    samples = centers[:, None, :2] + normal[:, None, :] * offsets[None, :, None]
    surface = cloud[(cloud[:, 2] > start[2] - 0.09) & (cloud[:, 2] < end[2] + 0.09)]
    require(len(surface) > 0, "无坡面点云")
    dist, idx = cKDTree(surface[:, :2]).query(samples)
    heights = surface[idx, 2]
    z = np.median(heights, axis=1)
    require(
        dist.max() < 0.075 and abs(heights - z[:, None]).max() < 0.045,
        "坡面宽度不足、落差或观测缺口",
    )
    require(
        abs(z - centers[:, 2]).max() < 0.08 and abs(np.diff(z)).max() < 0.045,
        "轨迹高度与坡面不一致或存在台阶",
    )
    require(
        np.max(np.abs(z[4:] - z[:-4]) / (s[4:] - s[:-4])) < 0.48
        and np.min(z[4:] - z[:-4]) > -0.035,
        "坡度异常",
    )
    require(
        abs(z[:8] - start[2]).max() < 0.035 and abs(z[-8:] - end[2]).max() < 0.035,
        "坡前或坡后缺少平稳过渡区",
    )
    dist, idx = cKDTree(centers[:, :2]).query(cloud[:, :2])
    require(
        not np.any((dist < width) & (cloud[:, 2] - z[idx] > 0.05) & (cloud[:, 2] - z[idx] <= HEADROOM)),
        "坡道内有凸起或障碍",
    )
    return np.column_stack([centers[:, :2], z, angles]).tolist()


def ramp_region(config, line):
    """The only exception to the flat mask is the surveyed ramp corridor."""
    from multi_robot_navigation.core.arena import overlaps, contains

    x, y = np.asarray(line).T[:2]
    pad = max(config["footprint"]) + 0.06
    team = config["team"]
    side = x if team == "blue" else -x
    require(
        np.min(side) > 1.5 + pad and np.max(side) < 5.5 - pad and np.max(abs(y)) < 5.5 - pad,
        "坡道越过边界或侵入 L2",
    )
    transfer = config["model"]["l1"]["transfer_" + team]
    require(not overlaps(transfer, x, y, pad, pad).any(), "坡面轨迹侵入传递区")
    strips = [
        box
        for box in config["model"]["ground"]["forbidden"]
        if box[0] * box[2] > 0
        and abs(box[0]) in (3, 4)
        and abs(box[2]) in (3, 4)
        and (box[0] > 0) == (team == "blue")
    ]
    require(len(strips) == 1, "无法确定本方坡道投影")
    strip = strips[0]
    require(contains(strip, x, y).any(), "未经过本方坡道区域")
    for k in ("ground", "l1"):
        for box in config["levels"][k].get("exclude", []):
            require(not overlaps(box, x, y, pad, pad).any(), "坡道侵入实测排除区")
