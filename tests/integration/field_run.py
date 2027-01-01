"""Synthetic, no hardware. The inclined strip is a fixture, not a venue survey."""

from pathlib import Path
import math
import sys
import shutil
import json
import tempfile
import yaml
import numpy as np
from scipy.spatial.transform import Rotation
from br_bringup.compile_field import compile_site, read
from br_bringup.geometry import extrinsics, pose
from br_bringup.point_ui import tasks
from br_bringup.mission_route import Follower, plan

FM = pose([0.83, -0.91, 0.72, 0, 0, 0.302])
EMPTY = np.empty((0, 2))


def fixture(root):
    import open3d as o3d

    src = Path(__file__).resolve().parents[2]
    folder = root / "maps/school"
    folder.mkdir(parents=True)
    for key in (
        "field/robot.yaml",
        "field/arena_v4.yaml",
        "src/FASTLIO2_ROS2/fastlio2/config/lio.yaml",
    ):
        (root / key).parent.mkdir(exist_ok=True, parents=True)
        shutil.copy(src / key, root / key)
    (root / "field/start_poses.yaml").write_text("{}")
    ib, _ = extrinsics(
        read(root / "field/robot.yaml"), read(root / "src/FASTLIO2_ROS2/fastlio2/config/lio.yaml")
    )
    x, y = np.mgrid[-1.5:5.51:0.025, -5.5:5.51:0.025].reshape(2, -1)
    z = np.where((x <= 3) & (abs(y) <= 3), 0.6, 0.0)
    z[(abs(x) <= 1.5) & (abs(y) <= 1.5)] = 0.9
    slope = (x > 2.23) & (abs(y - 2.2) < 0.51)
    z[slope] = height(x[slope])
    cloud = [np.c_[x, y, z]]
    a, b = np.mgrid[-1.5:1.51:0.025, 0.6:0.91:0.025].reshape(2, -1)
    for side in [-1.5, 1.5]:
        cloud.extend([np.c_[a * 0 + side, a, b], np.c_[a, a * 0 + side, b]])
    xyz = np.vstack(cloud)
    xyz += np.random.default_rng(63).normal(0, 0.001, xyz.shape)
    pc = o3d.geometry.PointCloud()
    pc.points = o3d.utility.Vector3dVector((xyz - FM[:3, 3]) @ FM[:3, :3])
    o3d.io.write_point_cloud(str(folder / "map.pcd"), pc)
    points = [
        [4.82, -4.8, 0, math.pi / 2],
        [4.82, 2.2, 0, math.pi],
        [2.23, 2.2, 0.6, math.pi],
        [1.38, 2.23, 0.6, math.pi / 2],
        [2.25, -2.25, 0.6, 0],
        [0.25, 2.3, 0.6, 0],
        [0.25, -2.3, 0.6, 0],
        [-0.81, 0.22, 0.9, 0],
        [0.81, 0.22, 0.9, 0],
        [-0.81, -0.22, 0.9, 0],
        [0.81, -0.22, 0.9, 0],
        [1.85, 2.25, 0.6, 0],
        [2.17, 0, 0.6, math.pi],
    ]
    keys = []
    marks = {}
    for i, (x, y, z, h) in enumerate(points):
        if i == 2:
            for u in np.linspace(4.82, 2.23, 14)[1:-1]:
                keys.append(pose([u, y, height(u), 0, 0, h]))
        t = pose([x, y, z, 0, 0, h])
        marks[tasks()[i][0]] = dict(
            keyframe=len(keys), map_from_base=(np.linalg.inv(FM) @ t).tolist()
        )
        keys.append(t)
    (folder / "waypoints.yaml").write_text(yaml.safe_dump(dict(frame="map", points=marks)))
    with (folder / "poses.txt").open("w") as stream:
        for i, t in enumerate(keys):
            m = np.linalg.inv(FM) @ t @ np.linalg.inv(ib)
            q = Rotation.from_matrix(m[:3, :3]).as_quat()
            print(f"{i}.pcd", *m[:3, 3], q[3], *q[:3], file=stream)


def height(x):
    return np.clip((4.22 - x) * 0.6 / 1.39, 0, 0.6)


def simulate(root):
    fixture(root)
    build = compile_site(root, "school", "blue", 0.03)
    data = json.loads((build / "graph.json").read_text())
    print(data["calibration"])
    assert np.linalg.norm(pose(data["calibration"]["field_from_map"]) - FM) < 0.01
    parts = plan(data, "1", "4")
    assert [e["id"] for e in parts] == ["1-2", "2-3", "3-4"]
    with np.load(build / "layers.npz") as files:
        free = {k[:-5]: files[k] for k in files if k.endswith("_free")}
    rows = []
    for slip in (0.0, 0.15, 0.30):
        f = Follower(data, free, parts)
        p = np.array(data["nodes"]["1"]["pose"])
        for i in range(3000):
            edge = f.parts[0]
            pitch = -math.atan(0.6 / 1.39) if edge["kind"] == "up" and 2.83 < p[0] < 4.22 else 0.0
            vx, vy, w = f.step(p, i * 0.05, EMPTY, pitch, 0.0)
            c, s = math.cos(p[3]), math.sin(p[3])
            p[:2] += (
                0.05 * np.array([vx * c - vy * s, vx * s + vy * c]) * (1 - slip) * math.cos(pitch)
            )
            p[3] += w * 0.05
            if edge["kind"] == "up":
                p[2] = height(p[0])
            rows.append([slip, i * 0.05, *p, vx, vy, w])
            if not f.parts:
                break
        err = math.dist(p[:2], data["nodes"]["4"]["pose"][:2]) * 1000
        print("slip", slip, "elapsed", i * 0.05, "XY mm", err)
        assert not f.parts and err < 15
    np.savetxt(build / "simulation.csv", rows, delimiter=",", header="slip,t,x,y,z,yaw,vx,vy,w")
    print("PASS field + layers + uphill simulation", build)
    return data, free, build


if __name__ == "__main__":
    if len(sys.argv) > 1:
        simulate(Path(sys.argv[1]))
    else:
        with tempfile.TemporaryDirectory() as tmp:
            simulate(Path(tmp))
