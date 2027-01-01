"""Half field without a loop, followed by a consistent map frame correction."""

import tempfile
from pathlib import Path
from types import SimpleNamespace
import os
import math
import numpy as np
import yaml
import open3d as o3d
from field_run import fixture, FM
from br_bringup.geometry import pose, extrinsics
from br_bringup.half_field import estimate, finalize, read
from br_bringup.compile_field import compile_site
from br_bringup.terrain import track
from br_bringup.survey import observed
from br_bringup.point_ui import LiveField

with tempfile.TemporaryDirectory() as d:
    root = Path(d)
    fixture(root)
    folder = root / "maps/school"
    prior = [4.83, -4.81, 0, 0, 0, math.pi / 2 + 0.018]
    (root / "field/start_poses.yaml").write_text(yaml.safe_dump({"blue_ground1": prior}))
    src = read(folder / "waypoints.yaml")
    src["loop_count"] = 0
    (folder / "waypoints.yaml").write_text(yaml.safe_dump(src))
    model = read(root / "field/arena_v4.yaml")
    ib, _ = extrinsics(
        read(root / "field/robot.yaml"), read(root / "src/FASTLIO2_ROS2/fastlio2/config/lio.yaml")
    )
    poses = track(folder / "poses.txt", ib)
    marks = observed(folder)
    indices = {k: v["keyframe"] for k, v in src["points"].items()}
    pc = o3d.io.read_point_cloud(str(folder / "map.pcd"))
    xyz = np.asarray(pc.points)
    x, y, z = (xyz @ FM[:3, :3].T + FM[:3, 3]).T
    wall = (z > 0.63) & (z < 0.87)
    east = abs(x - 1.5) < 0.02
    north = abs(y - 1.5) < 0.02
    south = abs(y + 1.5) < 0.02
    for label, mask in [
        ("EN", east | north),
        ("ES", east | south),
        ("E", east),
        ("NS", north | south),
    ]:
        cloud = xyz[~wall | mask]
        try:
            m, r = estimate(cloud, marks, indices, poses, model, "blue", prior, 0.03)
        except ValueError as exc:
            assert label in ("E", "NS") and "PARTIAL" in str(exc), (label, exc)
            print("PASS rejected", label, exc)
            continue
        assert label in ("EN", "ES") and np.linalg.norm(m - FM) < 0.01, (label, r)
        print("PASS", label, r)
    cloud = xyz[~wall | east | north]
    for invalid in [dict(indices, L1_ramp_out=0), {}]:
        try:
            estimate(cloud, marks, invalid, poses, model, "blue", prior, 0.03)
        except ValueError:
            continue
        raise AssertionError("missing ramp accepted")
    pc.points = o3d.utility.Vector3dVector(cloud)
    assert o3d.io.write_point_cloud(str(folder / "map.pcd"), pc)
    report = finalize(root, folder, "blue", 0.03)
    assert report["loop_count"] == 0 and (folder / "field_points.json").is_file()
    assert (compile_site(root, "school", "blue", 0.03) / "graph.json").is_file()
    os.environ.update(UP_WS=d, BR_TEAM="blue", BR_MAX_ERROR=".03")
    live = LiveField()
    for loops, shift in enumerate([np.eye(4), pose([0.01, -0.03, 0.01, 0, 0, 0.006])]):
        state = SimpleNamespace(
            key_count=len(poses),
            loop_count=loops,
            names=list(marks),
            keys=list(indices.values()),
            trajectory=(shift @ poses).ravel(),
            stamps=[0] * len(poses),
            poses=(shift @ np.stack(list(marks.values()))).ravel(),
            current_pose=(shift @ poses[-1]).ravel(),
            map_xyz=(cloud @ shift[:3, :3].T + shift[:3, 3]).ravel(),
        )
        text = live.update(lambda action: state, state)
        assert "候选通过" in text and np.linalg.norm(live.transform @ shift - FM) < 0.01, text
    print("PASS live recomputation and final alignment without loop")
