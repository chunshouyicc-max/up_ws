"""Exercise the native process with independent RGB-D fixtures from the Python route."""
import json
from pathlib import Path
import subprocess
import sys
import tempfile

import cv2
import numpy as np

binary, root = map(Path, sys.argv[1:3])
from scipy.spatial.transform import Rotation


def ray_box_depth(rays, rotation, center, side):
    direction = rays @ rotation
    offset = center @ rotation
    with np.errstate(divide="ignore"):
        a = (offset - side / 2) / direction
        b = (offset + side / 2) / direction
    near = np.minimum(a, b).max(axis=1)
    far = np.maximum(a, b).min(axis=1)
    return np.where((far >= near) & (near > 0), near, np.nan)


def synthetic(angles):
    h, w = 240, 320
    k = np.array([[420, 0, w/2], [0, 420, h/2], [0, 0, 1.]], float)
    rotation = Rotation.from_euler('xyz', angles, degrees=True).as_matrix()
    center = np.array([.015, -.01, .85])
    y, x = np.indices((h, w))
    rays = np.stack(((x-w/2)/420, (y-h/2)/420, np.ones_like(x)), axis=-1)
    z = ray_box_depth(rays.reshape(-1, 3), rotation, center, .2).reshape(h, w)
    mask = np.isfinite(z)
    depth = np.nan_to_num(z).astype('float32')
    local = (rays * depth[..., None] - center) @ rotation
    rgb = np.where(local[..., 2:] > 0, [20,20,220], [220,30,20]).astype('uint8')
    rgb[~mask] = 60
    return rgb, depth, mask, k, np.zeros(5), rotation, center


def solve(folder):
    command = [str(binary), '--root', str(root), '--source', 'rgbd', '--headless',
               '--input', str(folder), '--mask', str(folder / 'mask.png')]
    result = json.loads(subprocess.check_output(command, text=True))
    assert result['process_ms'] >= result['pose_ms'] >= 0
    assert 'rx_to_pose_ms' not in result
    stamps = json.loads((folder / 'result.json').read_text()).get('sensor_times')
    if stamps is None:
        assert result['sensor_times'] is None
    else:
        expected = 3 if stamps['color_domain'] == stamps['depth_domain'] else None
        assert result['sensor_times']['color_minus_depth_ms'] == expected
    return result['poses']


with tempfile.TemporaryDirectory() as temporary:
    folder = Path(temporary)
    for angles in [(0, 90, 25), (0, 25, 20), (24, 32, 12), (0, 0, 20)]:
        rgb, depth, mask, k, _, rotation, center = synthetic(angles)
        height, width = depth.shape
        intrinsics = dict(width=width, height=height, fx=k[0, 0], fy=k[1, 1],
                          cx=k[0, 2], cy=k[1, 2])
        meta = dict(depth_aligned_to='color', depth_unit='raw',
                    depth_scale_m_per_unit=.001, color_intrinsics=intrinsics)
        (folder / 'result.json').write_text(json.dumps(meta))
        assert cv2.imwrite(str(folder / 'rgb.png'), rgb)
        assert cv2.imwrite(str(folder / 'mask.png'), mask.astype('uint8') * 255)
        assert cv2.imwrite(str(folder / 'depth.png'), np.rint(depth * 1000).astype('uint16'))
        pose, = solve(folder)
        matrix = np.asarray(pose['transform_matrix'])
        assert pose['orientation_valid'] and np.dot(matrix[:3, 2], rotation[:, 2]) > .98, pose
        assert np.linalg.norm(matrix[:3, 3] - center) < .012, pose
        assert np.allclose(matrix[:3, 3] * [1, -1, 1], pose['center_y_up_m'])
    for domain in ['camera', 'system']:
        meta['sensor_times'] = dict(color_ms=123, depth_ms=120, color_domain='camera', depth_domain=domain)
        (folder / 'result.json').write_text(json.dumps(meta))
        assert solve(folder)
    assert cv2.imwrite(str(folder / 'depth.png'), np.zeros_like(depth, dtype='uint16'))
    assert solve(folder) == [], 'missing depth yielded a pose'

    # A partially cropped three-face view constrains the center. One cropped
    # plane alone leaves translation along that plane ambiguous.
    for angles, recoverable in [((24, 32, 12), True), ((0, 0, 20), False)]:
        rgb, depth, mask, k, _, rotation, center = synthetic(angles)
        top = int(np.where(mask)[0].min()) + 20
        h, w = depth[top:].shape
        meta['color_intrinsics'] = dict(width=w, height=h, fx=k[0, 0], fy=k[1, 1],
                                        cx=k[0, 2], cy=k[1, 2] - top)
        (folder / 'result.json').write_text(json.dumps(meta))
        assert cv2.imwrite(str(folder / 'rgb.png'), rgb[top:])
        assert cv2.imwrite(str(folder / 'mask.png'), mask[top:].astype('uint8') * 255)
        assert cv2.imwrite(str(folder / 'depth.png'), np.rint(depth[top:] * 1000).astype('uint16'))
        poses = solve(folder)
        if recoverable:
            pose, = poses
            matrix = np.asarray(pose['transform_matrix'])
            assert np.linalg.norm(matrix[:3, 3] - center) < .012
            assert matrix[:3, 2] @ rotation[:, 2] > .98
        else:
            assert not poses

    # Off-axis but still single-face: render rays through the known 200 mm square.
    # The sampled strip is behind the face and occupies <2% of the mask.
    k = np.array([[612., 0, 314], [0, 611., 238], [0, 0, 1.]])
    y, x = np.indices((480, 640))
    rays = np.stack(((x-314)/612, (y-238)/611, np.ones_like(x)), axis=-1)
    center = np.array([.211, .026, .658])
    normal = np.array([np.sin(.42), 0., np.cos(.42)])
    red_axis = np.array([normal[2], 0., -normal[0]])
    depth = (center @ normal - .1) / (rays @ normal)
    local = rays * depth[..., None] - center
    mask = (abs(local @ red_axis) < .1) & (abs(local[..., 1]) < .1)
    rgb = np.zeros((480, 640, 3), np.uint8)
    rgb[mask] = [220, 30, 20]
    rgb[mask & (local @ red_axis > 0)] = [20, 20, 220]
    meta['color_intrinsics'] = dict(width=640, height=480, fx=k[0,0], fy=k[1,1], cx=314, cy=238)
    (folder / 'result.json').write_text(json.dumps(meta))
    assert cv2.imwrite(str(folder / 'rgb.png'), rgb)
    assert cv2.imwrite(str(folder / 'mask.png'), mask.astype('uint8') * 255)
    dist = cv2.distanceTransform(mask.astype('uint8'), cv2.DIST_L1, 3)
    for shift in [0, 1, 2]:
        noisy = depth.copy()
        noisy[(dist == 3 + shift) & (x > 540)] += .30
        assert cv2.imwrite(str(folder / 'depth.png'), np.rint(noisy * mask * 1000).astype('uint16'))
        pose, = solve(folder)
        matrix = np.asarray(pose['transform_matrix'])
        assert pose['edge_background_points'] > 0
        assert pose['depth_rmse_m'] < .002 and pose['mask_iou'] > .97
        assert np.linalg.norm(matrix[:3, 3] - center) < .002
        assert matrix[:3, 2] @ red_axis > .999
    # The same discrepancy in the interior cannot be discarded as an edge.
    noisy = depth.copy()
    noisy[(x > 500) & (x < 505) & (abs(y-260) < 65)] += .30
    assert cv2.imwrite(str(folder / 'depth.png'), np.rint(noisy * mask * 1000).astype('uint16'))
    assert not solve(folder)

    # A nearly front-facing cube. The thin top plane is noisy and the
    # depth sensor sometimes misses points there while the mask stays put.
    rotation = Rotation.from_euler('xyz', [140., 83., 49.], degrees=True).as_matrix()
    center = np.array([-.117, .156, .84])
    depth = ray_box_depth(rays.reshape(-1,3), rotation, center, .2).reshape(x.shape)
    mask = np.isfinite(depth)
    local = (rays * np.nan_to_num(depth)[..., None] - center) @ rotation
    rgb[:] = 0
    rgb[mask] = [220, 30, 20]
    rgb[mask & (local[..., 2] > 0)] = [20, 20, 220]
    assert cv2.imwrite(str(folder / 'rgb.png'), rgb)
    assert cv2.imwrite(str(folder / 'mask.png'), mask.astype('uint8') * 255)
    rng = np.random.default_rng(42)
    centers = []
    for _ in range(6):
        noisy = depth[mask] + rng.normal(0, .002, mask.sum())
        top = local[mask,2] > .0999
        noisy[top] += rng.normal(0, .025, top.sum())
        noisy[top & (rng.random(mask.sum()) < .25)] = 0
        mm = np.zeros(mask.shape, np.uint16)
        mm[mask] = np.rint(noisy * 1000).astype(np.uint16)
        assert cv2.imwrite(str(folder / 'depth.png'), mm)
        pose, = solve(folder)
        centers.append(pose['translation_vector_m'])
        assert pose['orientation_valid']
    assert np.max(np.linalg.norm(np.array(centers)-center,axis=1)) < .005
    assert np.max(np.linalg.norm(np.diff(centers,axis=0),axis=1)) < .003

    # A narrow right face near 0.49 m. Verify the actual 3D pose and not
    # just its overlay; a small depth perturbation must not flip the red axis.
    rotation = Rotation.from_euler('xyz', [-99.3, 65.3, 168.0], degrees=True).as_matrix()
    center = np.array([.043, .007, .488])
    depth = ray_box_depth(rays.reshape(-1, 3), rotation, center, .2).reshape(x.shape)
    mask = np.isfinite(depth)
    local = (rays * np.nan_to_num(depth)[..., None] - center) @ rotation
    rgb[:] = 0
    rgb[mask] = [220, 30, 20]
    rgb[mask & (local[..., 2] > 0)] = [20, 20, 220]
    assert cv2.imwrite(str(folder / 'rgb.png'), rgb)
    assert cv2.imwrite(str(folder / 'mask.png'), mask.astype('uint8') * 255)
    for bias in [0., -.002]:
        mm = np.rint(np.nan_to_num(depth + bias) * 1000).astype('uint16')
        assert cv2.imwrite(str(folder / 'depth.png'), mm)
        pose, = solve(folder)
        matrix = np.asarray(pose['transform_matrix'])
        assert np.linalg.norm(matrix[:3, 3] - center) < .006
        assert matrix[:3, 2] @ rotation[:, 2] > .995
        assert pose['mask_iou'] > .97

    # RGB and depth agree, but the detector has shifted two pixels right.
    rgb, depth, mask, k, _, rotation, center = synthetic((0, 90, 0))
    meta['color_intrinsics'] = dict(width=320, height=240, fx=420, fy=420, cx=160, cy=120)
    meta.update(depth_unit='meters', depth_file='depth_m.tiff')
    (folder / 'result.json').write_text(json.dumps(meta))
    assert cv2.imwrite(str(folder / 'depth_m.tiff'), depth)
    assert cv2.imwrite(str(folder / 'mask.png'), np.roll(mask, 2, axis=1).astype('uint8') * 255)
    assert cv2.imwrite(str(folder / 'rgb.png'), rgb)
    pose, = solve(folder)
    assert pose['rgb_fit'] == 'accepted' and pose['orientation_valid']
    error = np.linalg.norm(np.array(pose['translation_vector_m']) - center)
    assert error < .003
    assert cv2.imwrite(str(folder / 'rgb.png'), np.full_like(rgb, 100))
    fallback, = solve(folder)
    assert fallback['rgb_fit'] == 'no_edge'
    assert error < np.linalg.norm(np.array(fallback['translation_vector_m']) - center)
