"""T_a_b maps homogeneous coordinates from b into a. Metres, radians."""
import argparse
import csv
import hashlib
from pathlib import Path

import numpy as np
import yaml
from scipy.spatial.transform import Rotation


def pose(values):
    v = np.asarray(values, dtype=float)
    if v.shape != (6,) or not np.isfinite(v).all():
        raise ValueError('Expected finite x,y,z,roll,pitch,yaw')
    t = np.eye(4)
    t[:3, :3] = Rotation.from_euler('xyz', v[3:]).as_matrix()
    t[:3, 3] = v[:3]
    return t


def xyzrpy(t):
    return t[:3, 3].tolist() + Rotation.from_matrix(t[:3, :3]).as_euler('xyz').tolist()


def extrinsics(robot, lio):
    # LIO converts lidar points to its IMU/body frame using T_i_l.
    i_l = np.eye(4)
    i_l[:3, :3] = np.reshape(lio['r_il'], (3, 3))
    i_l[:3, 3] = lio['t_il']
    return i_l @ np.linalg.inv(pose(robot['base_from_lidar'])), i_l


def fit(rows):
    if any(r['role'] not in ('fit', 'check') for r in rows):
        raise ValueError('Unknown role')
    mask = np.array([r['role'] == 'fit' for r in rows], dtype=bool)
    if mask.sum() < 2 or mask.all():
        raise ValueError('Need two fit points and a separate check point')
    points = np.array([[float(r[k]) for k in ('mx','my','mz','fx','fy','fz')] for r in rows])
    if not np.isfinite(points).all():
        raise ValueError('Invalid coordinates')
    m, f = points[:, :3], points[:, 3:]
    for p in (m, f):
        if np.linalg.matrix_rank(p[:, :2] - p[0, :2], tol=1e-5) < 2:
            raise ValueError('Need non-collinear geometry')
    a, b = m[mask].mean(0), f[mask].mean(0)
    u, v = (m[mask]-a)[:, :2], (f[mask]-b)[:, :2]
    dot, cross = (u*v).sum(), (u[:,0]*v[:,1]-u[:,1]*v[:,0]).sum()
    if np.hypot(dot, cross) < 1e-6:
        raise ValueError('Degenerate baseline')
    t = pose([0,0,0,0,0,np.arctan2(cross, dot)])
    t[:3, 3] = b - t[:3,:3] @ a
    errors = np.linalg.norm(m @ t[:3,:3].T + t[:3,3] - f, axis=1)
    return t, float(errors[mask].max()), float(errors[~mask].max())


def digest(path):
    with path.open('rb') as stream:
        return hashlib.file_digest(stream, 'sha256').hexdigest()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('map_dir', type=Path)
    parser.add_argument('points', type=Path)
    parser.add_argument('--max-error', type=float, required=True)
    args = parser.parse_args()
    with args.points.open() as stream:
        t, train, check = fit(list(csv.DictReader(stream)))
    print('fit max (m)', train, 'check max (m)', check)
    if not np.isfinite(args.max_error) or max(train, check) > args.max_error:
        raise SystemExit('Alignment rejected')
    data = dict(field_from_map=xyzrpy(t), fit_max_m=train, check_max_m=check,
                map_sha256=digest(args.map_dir/'map.pcd'))
    if (args.map_dir/"alignment.yaml").exists():
        raise FileExistsError("Existing alignment")
    export_points(args.map_dir, t)
    with (args.map_dir/'alignment.yaml').open('x') as out:
        yaml.safe_dump(data, out)


def export_points(folder, f_m):
    """Derive a candidate graph; never overwrite commissioned edges."""
    import json
    raw = folder/'waypoints.yaml'
    if not raw.exists():
        return
    snap = yaml.safe_load(raw.read_text())
    if snap['frame'] != 'map':
        raise ValueError('Expected PGO points in map')
    nodes = {}
    for name, mark in snap['points'].items():
        fb = f_m @ np.array(mark['map_from_base'])
        q = Rotation.from_matrix(fb[:3,:3]).as_quat()
        nodes[str(name)] = dict(position=dict(zip('xyz',fb[:3,3].tolist())),
                                orientation=dict(zip('xyzw',q.tolist())))
    with (folder/'field_points.json').open('x') as out:
        json.dump(dict(nodes=nodes,edges=[]),out,ensure_ascii=False,indent=2,allow_nan=False)
