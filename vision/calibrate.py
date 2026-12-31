"""Solve one base_link <- color_optical transform from surveyed board corners."""
import csv
import json
import sys
from pathlib import Path

import cv2
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

from board import NAME, XY, detect
from extrinsic import array, require


def references(row):
    tl, tr, bl = array(row['tl_tr_bl_mm'], (3, 3)) / 1000
    ex, ey = tr-tl, bl-tl
    require(abs(np.linalg.norm(ex)-.245) <= .002 and abs(np.linalg.norm(ey)-.175) <= .002
            and abs(ex @ ey)/(.245*.175) < .015, '板角坐标错误，检查 TL/TR/BL、毫米单位和直角')
    ex /= np.linalg.norm(ex)
    ey -= ex * (ex @ ey)
    ey /= np.linalg.norm(ey)
    basis = np.array([ex, ey])
    ids = np.asarray(row['ids'])
    require(ids.ndim == 1 and ids.dtype.kind in 'iu' and len(ids) >= 12
            and len(set(ids)) == len(ids) and ids.min() >= 0 and ids.max() < 24, '角点不足或 ID 错误')
    local = XY[ids] - [.1225, .0875]
    center = tl + np.array([.1225, .0875]) @ basis
    return center + local @ basis, array(row['pixels'], (len(ids), 2)), center, local


def fit(data):
    require(data['board'] == NAME and data['camera_serial'], '板型或相机错误')
    profile = array(data['color_profile'], (11,))
    w, h, fx, fy, cx, cy = profile[:6]
    require((w, h) == (640, 480) and min(fx, fy) > 0 and 0 < cx < w and 0 < cy < h,
            '需要 game_1 的 640x480 彩色内参')
    k = np.array([[fx, 0., cx], [0., fy, cy], [0., 0., 1.]])
    d = profile[6:]
    rows = data['samples']
    require(all(s['split'] in ('fit', 'check') for s in rows), '未知数据分组')
    refs = [references(s) for s in rows]
    train = [r for r, s in zip(refs, rows) if s['split'] == 'fit']
    require(len(train) >= 6 and len(refs)-len(train) >= 3, '至少 6 个拟合板位和 3 个独立检查板位')
    centers = np.array([r[2] for r in refs])
    require(all(np.linalg.norm(c-other) > .02 for i, c in enumerate(centers)
                for other in centers[:i]), '板位重复或中心间距不足 20 mm')
    points = np.vstack([r[0] for r in train])
    pixels = np.vstack([r[1] for r in train])
    require(np.ptp(pixels, axis=0)[0] >= 180 and np.ptp(pixels, axis=0)[1] >= 120,
            '拟合角点图像覆盖不足，移动板位')
    require(np.linalg.svd(points-points.mean(0), compute_uv=False)[-1]/len(points)**.5 > .015,
            '拟合点近共面，增加高度或倾角变化')
    ok, rv, tv = cv2.solvePnP(points, pixels, k, d, flags=cv2.SOLVEPNP_SQPNP)
    require(ok, '初始 PnP 失败')

    def residual(p, xyz, uv):
        return cv2.projectPoints(xyz, p[:3], p[3:], k, d)[0].reshape(-1, 2)-uv

    sol = least_squares(lambda p: residual(p, points, pixels).ravel(), np.r_[rv.ravel(), tv.ravel()],
                        loss='soft_l1', f_scale=.7)
    require(sol.success, '优化未收敛')
    cb = np.eye(4)
    cb[:3, :3] = Rotation.from_rotvec(sol.x[:3]).as_matrix()
    cb[:3, 3] = sol.x[3:]
    bc = np.linalg.inv(cb)
    report = []
    for s, (xyz, uv, center, local) in zip(rows, refs):
        require(np.all(xyz @ cb[2, :3] + cb[2, 3] > 0), '角点位于相机背面')
        tl, tr, bl = np.asarray(s['tl_tr_bl_mm']) / 1000
        require(np.dot(np.cross(tr-tl, bl-tl), center-bc[:3,3]) > 0,
                '板面反向，请核对 TL / TR / BL')
        err = residual(sol.x, xyz, uv)
        item = dict(image=s['image'], split=s['split'], count=len(uv),
                    rms_px=float(np.sqrt(np.mean(np.sum(err**2, axis=1)))))
        if s['split'] == 'check':
            # Independent planar board pose: do not seed with the fitted transform.
            ok, _, pos = cv2.solvePnP(np.c_[local, np.zeros(len(local))], uv, k, d,
                                     flags=cv2.SOLVEPNP_ITERATIVE)
            require(ok and pos[2, 0] > 0, '独立板位 PnP 失败')
            delta = (bc[:3, :3] @ pos.ravel() + bc[:3, 3] - center)*1000
            item.update(delta_mm=delta.tolist(), xy_mm=float(np.linalg.norm(delta[:2])))
        report.append(item)
    passed = all(r['rms_px'] <= 1.0 and ('xy_mm' not in r or
                 (r['xy_mm'] <= 10 and abs(r['delta_mm'][2]) <= 10)) for r in report)
    return dict(parent='base_link', child='color_optical', board=NAME, passed=passed,
                camera_serial=data['camera_serial'], color_profile=profile.tolist(),
                base_from_color_optical=bc.tolist(), samples=report)


def capture(folder):
    import pyrealsense2 as rs
    folder.mkdir(parents=True, exist_ok=False)
    pipeline, config = rs.pipeline(), rs.config()
    devices = [dev for dev in rs.context().query_devices()
               if 'D435' in dev.get_info(rs.camera_info.name)]
    require(len(devices) == 1, '请只连接一台 D435/D435i')
    dev = devices[0]
    serial = dev.get_info(rs.camera_info.serial_number)
    config.enable_device(serial)
    fps = 15 if dev.get_info(rs.camera_info.usb_type_descriptor).startswith('2') else 30
    config.enable_stream(rs.stream.color, 640, 480, rs.format.bgr8, fps)
    config.enable_stream(rs.stream.depth, 640, 480, rs.format.z16, fps)
    stream = pipeline.start(config)
    try:
        k = stream.get_stream(rs.stream.color).as_video_stream_profile().get_intrinsics()
        require(k.model in (rs.distortion.none, rs.distortion.brown_conrady)
                or not any(k.coeffs), '非零特殊畸变需先校正')
        data = dict(board=NAME, camera_serial=serial,
                    color_profile=[640, 480, k.fx, k.fy, k.ppx, k.ppy, *k.coeffs], samples=[])
        while True:
            im = np.asanyarray(pipeline.wait_for_frames().get_color_frame().get_data()).copy()
            ids, uv = detect(im)
            view = im.copy()
            for u, v in uv:
                cv2.circle(view, (round(u), round(v)), 3, (0, 255, 0), -1)
            cv2.putText(view, f'{len(ids)}/24  F fit   V check   Q finish', (8, 28),
                        cv2.FONT_HERSHEY_SIMPLEX, .65, (0, 0, 255), 2)
            cv2.imshow('BR ChArUco', view)
            key = cv2.waitKey(1) & 255
            if key in (27, ord('q')):
                break
            if key not in (ord('f'), ord('v')) or len(ids) < 12:
                continue
            split = 'fit' if key == ord('f') else 'check'
            name = f"{len(data['samples'])+1:02d}-{split}.png"
            require(cv2.imwrite(str(folder/name), im), '保存图像失败')
            data['samples'].append(dict(image=name, split=split,
                                        ids=ids, pixels=uv))
            tmp = folder/'samples.tmp'
            tmp.write_text(json.dumps(data, indent=2))
            tmp.replace(folder/'samples.json')
            with (folder/'survey.csv').open('a', newline='') as stream:
                writer = csv.writer(stream)
                if len(data['samples']) == 1:
                    writer.writerow(['image'] + [p+'_'+axis+'_mm' for p in ('TL','TR','BL') for axis in 'xyz'])
                writer.writerow([name] + ['']*9)
            print('已保存', name, '请记录 TL TR BL 三点', flush=True)
    finally:
        pipeline.stop()
        cv2.destroyAllWindows()


def solve(folder):
    require(not (folder/'result.json').exists(), '该批次已求解，请复制到新目录并只保留采集数据')
    data = json.loads((folder/'samples.json').read_text())
    with (folder/'survey.csv').open(encoding='utf-8-sig', newline='') as stream:
        reader = csv.reader(stream)
        require(next(reader, []) == ['image'] + [p+'_'+axis+'_mm' for p in ('TL','TR','BL') for axis in 'xyz'],
                'survey.csv 表头错误')
        coords = {}
        for row in reader:
            require(len(row) == 10 and row[0] not in coords and all(row), f'缺坐标或重复行 {row}')
            coords[row[0]] = array(row[1:], (9,)).reshape(3, 3)
    require(set(coords) == {s['image'] for s in data['samples']}, '测量记录和采集编号不一致')
    for sample in data['samples']:
        sample['tl_tr_bl_mm'] = coords[sample['image']]
    result = fit(data)
    for r in result['samples']:
        print(r)
    path = folder/'result.json'
    tmp = folder/'result.tmp'
    tmp.write_text(json.dumps(result, indent=2, allow_nan=False))
    tmp.replace(path)
    require(result['passed'], '检查未通过，详见 result.json，勿启用')
    print('PASS base_link <- color_optical', path)
    print(np.array(result['base_from_color_optical']))


if __name__ == '__main__':
    import datetime
    action = sys.argv[1]
    if action == 'capture':
        path = Path('calibration')/datetime.datetime.now().strftime('%Y%m%d-%H%M%S')
        print('采集目录', path)
        capture(path)
    else:
        solve(Path(sys.argv[2]))
