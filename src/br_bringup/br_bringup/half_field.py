"""Gravity-aligned half-field localization. No TF broadcaster or actuator output."""

import math
import os
from pathlib import Path
import numpy as np
import yaml
from scipy.optimize import least_squares
from .geometry import pose, xyzrpy, digest, extrinsics, export_points
from .terrain import require, rotate, yaw, ramp_region, track


def seed(start, prior):
    target = pose(prior)
    require(abs(start[2, 2] - 1) < 0.005 and abs(target[2, 2] - 1) < 0.005, "启动位未水平")
    fm = pose([0, 0, 0, 0, 0, yaw(target) - yaw(start)])
    fm[:3, 3] = target[:3, 3] - fm[:3, :3] @ start[:3, 3]
    return fm


def wall_fit(xyz, bounds, limit):
    """Search near predicted sides. Equal weight per face, no invented missing side."""
    samples = np.unique(np.round(xyz / 0.012), axis=0) * 0.012
    require(len(samples) >= 40, "PRIOR 立面观测不足")
    points = samples[:, :2]
    sides = [(0, bounds[2], "E"), (0, bounds[0], "W"), (1, bounds[3], "N"), (1, bounds[1], "S")]

    # Select a direction from long, vertically distributed strips. Reject
    # horizontal rails and compact posts even when their point density is high.
    def select(params, band):
        xy = rotate(points, params[0]) + params[1:]
        found = []
        for axis, side, label in sides:
            along = xy[:, 1 - axis]
            mask = (
                (abs(xy[:, axis] - side) < band)
                & (along > bounds[1 - axis] + 0.05)
                & (along < bounds[3 - axis] - 0.05)
            )
            if mask.sum() < 20:
                continue
            cells = np.unique(np.floor(along[mask] * 10))
            if len(cells) < 7 or np.ptp(along[mask]) < 0.8 or np.ptp(samples[mask, 2]) < 0.075:
                continue
            found.append((axis, side, label, points[mask], len(cells)))
        return found

    proposal = []
    for a in np.radians(np.arange(-3, 3.1, 0.25)):
        faces = select([a, 0, 0], 0.065)
        if faces:
            score = sum(n for *_, n in faces)
            proposal.append((score, -abs(a), a))
    require(proposal, "PRIOR 未提取稳定立面")
    params = np.array([max(proposal)[2], 0.0, 0.0])
    for band in (0.075, 0.05, 0.035):
        faces = select(params, band)
        labels = "".join(f[2] for f in faces)
        require(len({f[0] for f in faces}) == 2, "PARTIAL " + labels + " 需要另一方向立面")

        def residual(p):
            return np.concatenate(
                [
                    (rotate(pts, p[0])[:, axis] + p[axis + 1] - side)[
                        :: max(1, math.ceil(len(pts) / 20000))
                    ]
                    / math.sqrt(min(len(pts), 20000) / 100)
                    for axis, side, _, pts, _ in faces
                ]
            )

        params = least_squares(
            residual,
            params,
            loss="soft_l1",
            f_scale=0.01,
            bounds=([-0.08, -0.65, -0.65], [0.08, 0.65, 0.65]),
        ).x
    errors = {}
    for axis, side, label, pts, _ in faces:
        xy = rotate(pts, params[0]) + params[1:]
        errors[label] = float(np.sqrt(np.mean((xy[:, axis] - side) ** 2)))
        # Check each face separately so a long wall cannot hide a tilted short one.
        slope = np.polyfit(xy[:, 1 - axis], xy[:, axis], 1)[0]
        require(abs(slope) < 0.04, "立面方向不一致 " + label)
    require(max(errors.values()) <= limit, "立面残差超限")
    return params, errors


def estimate(cloud, marks, indices, trajectory, model, team, prior, limit):
    require(0 < limit <= 0.05, "误差限无效")
    name = team + "_ground1"
    require(name in marks, "WAIT 请记录 1 号启动位")
    initial = seed(marks[name], prior)
    sign = 1 if team == "blue" else -1
    require(sign * prior[0] > 3 and prior[1] < -3 and abs(prior[2]) <= limit, "启动区先验不符")
    l1, l2 = model["l1"]["z"], model["l2"]["z"]
    z = cloud[:, 2] + initial[2, 3]
    wall = cloud[(z > l1 + 0.045) & (z < l2 - 0.045)]
    wall = wall @ initial[:3, :3].T + initial[:3, 3]
    params, errors = wall_fit(wall, model["l2"]["bounds"], limit)
    a, x, y = params
    fm = pose([x, y, 0, 0, 0, a]) @ initial
    start_error = float(np.linalg.norm((fm @ marks[name])[:3, 3] - prior[:3]))
    require(start_error <= limit and abs(a) <= 0.05, "启动位与立面解冲突")
    require("G_ramp_in" in indices and "L1_ramp_out" in indices, "候选已拟合，等待 2→3 坡道核验")
    i, j = indices["G_ramp_in"], indices["L1_ramp_out"]
    require(0 <= i < j < len(trajectory), "需按 2→3 顺序连续上坡")
    approach = fm @ marks["G_ramp_in"]
    exit_pose = fm @ marks["L1_ramp_out"]
    path = np.vstack(
        [approach[:3, 3], (fm @ trajectory[i + 1 : j + 1])[:, :3, 3], exit_pose[:3, 3]]
    )
    # Trajectory is independent of the wall fit. It tests region and ascent,
    # not whether the corridor has sufficient support for driving.
    require(
        len(path) >= 5
        and np.max(np.linalg.norm(np.diff(path, axis=0), axis=1)) < 0.9
        and np.min(np.diff(path[:, 2])) > -0.065,
        "坡道轨迹间断或回退",
    )
    require(abs(path[0, 2]) <= limit and abs(path[-1, 2] - l1) <= limit, "坡道端点高度不符")
    rise = path[(path[:, 2] > 0.06) & (path[:, 2] < l1 - 0.06)]
    require(
        len(rise) >= 2
        and np.median(sign * rise[:, 0]) > 2.9
        and np.median(sign * rise[:, 0]) < 4.1,
        "上升段与坡道位置不符",
    )
    ramp_region(
        dict(team=team, model=model, levels={"ground": {}, "l1": {}}, footprint=[0.35] * 4), path
    )
    for base, step in [(approach, path[1] - path[0]), (exit_pose, path[-1] - path[-3])]:
        require(
            np.linalg.norm(step[:2]) > 0.08
            and np.dot(base[:2, 0], step[:2]) > 0.78 * np.linalg.norm(step[:2]),
            "坡道轨迹方向与停车朝向不符",
        )
    # Independent support-height evidence at the landing or on the L2 top.
    near = abs(z - l1) < 0.10
    xy = cloud[near, :2] @ fm[:2, :2].T + fm[:2, 3]
    h = z[near][np.linalg.norm(xy - path[-1, :2], axis=1) < 0.65]
    require(len(h) >= 20, "坡顶水平面观测不足")
    dz = float(abs(np.median(h) - l1))
    require(dz <= limit, "坡顶高度复核失败")
    return fm, dict(
        method="start_adjacent_ramp",
        field_from_map=xyzrpy(fm),
        faces_rms_m=errors,
        fit_max_m=max(errors.values()),
        start_error_m=start_error,
        yaw_correction_rad=float(a),
        landing_error_m=dz,
        check_max_m=max(start_error, dz, abs(float(path[0, 2])), abs(float(path[-1, 2]) - l1)),
    )


def automatic(cloud, marks, raw, trajectory, model, team, prior, limit):
    if prior is None:
        from .terrain import align

        return align(cloud, marks, model, team, None, limit)
    return estimate(
        cloud,
        marks,
        {k: v["keyframe"] for k, v in raw.items()},
        trajectory,
        model,
        team,
        prior,
        limit,
    )


def read(path):
    return yaml.safe_load(path.read_text())


def finalize(root, folder, team, limit):
    import open3d as o3d
    from .survey import observed, write_safe

    raw = read(folder / "waypoints.yaml")
    marks = observed(folder)
    require(team + "_ground1" in marks, "缺少 1 号启动点")
    cfg = root / "field"
    model = read(cfg / "arena_v4.yaml")
    prior = (read(cfg / "start_poses.yaml") or {}).get(team + "_ground1")
    ib, _ = extrinsics(
        read(cfg / "robot.yaml"), read(root / "src/FASTLIO2_ROS2/fastlio2/config/lio.yaml")
    )
    trajectory = track(folder / "poses.txt", ib)
    cloud = np.asarray(o3d.io.read_point_cloud(str(folder / "map.pcd")).points)
    fm, report = automatic(
        cloud[np.isfinite(cloud).all(1)],
        marks,
        raw["points"],
        trajectory,
        model,
        team,
        prior,
        limit,
    )
    report.update(map_sha256=digest(folder / "map.pcd"), loop_count=raw["loop_count"], team=team)
    write_safe(folder / "alignment.yaml", yaml.safe_dump(report, allow_unicode=True))
    export_points(folder, fm)
    return report


if __name__ == "__main__":
    import sys

    root = Path(os.environ["UP_WS"])
    print(
        "FIELD PASS",
        finalize(root, Path(sys.argv[1]), os.environ["BR_TEAM"], float(os.environ["BR_MAX_ERROR"])),
    )
