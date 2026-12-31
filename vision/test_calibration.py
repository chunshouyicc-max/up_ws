"""Hardware-free PDF -> camera pixels -> extrinsic -> base_link regression."""
import copy
import json
from pathlib import Path
import subprocess
import time

import cv2
import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from board import NAME, XY, detect
from calibrate import fit
from extrinsic import convert, load

K = np.array([[610., 0., 320.], [0., 608., 240.], [0., 0., 1.]])
BC = np.eye(4)
BC[:3, :3] = Rotation.from_euler('xyz', [2, 39, -3], degrees=True).as_matrix() @ np.array(
    [[0., 0., 1.], [-1., 0., 0.], [0., -1., 0.]])
BC[:3, 3] = [.34, -.018, .82]


def session(image=None):
    data = dict(board=NAME, camera_serial='test', color_profile=[640,480,610,608,320,240,0,0,0,0,0], samples=[])
    for i in range(12):
        r = Rotation.from_euler('xyz', [5*(i%4-2), 6*(i%3-1), i-5], degrees=True).as_matrix()
        t = np.array([.08*(i%3-1), .04*(i//3-1), .54+.09*(i%4)])
        offsets = np.array([[-.1225,-.0875,0],[.1225,-.0875,0],[-.1225,.0875,0]])
        refs = ((offsets @ r.T + t) @ BC[:3,:3].T + BC[:3,3])*1000
        h = K @ np.column_stack([r[:,:2], t+r@offsets[0]])
        if image is None:
            uv = cv2.perspectiveTransform(XY[None], h)[0]
            ids = list(range(24))
        else:
            warp = h @ np.array([[.0001,0,-.026],[0,.0001,-.017],[0,0,1]])
            rgb = cv2.warpPerspective(image, warp, (640,480), borderValue=(210,)*3)
            ids, uv = detect(cv2.GaussianBlur(rgb, (3,3), .65))
            assert len(ids) >= 12, (i, ids)
        data['samples'].append(dict(image=str(i), tl_tr_bl_mm=refs.tolist(), pixels=np.asarray(uv).tolist(),
                                    ids=ids, split='fit' if i<9 else 'check'))
    return data


def test_pdf_and_fit(tmp_path):
    pdf = Path(__file__).with_name('BR-Charuco-A4.pdf')
    subprocess.run(['pdftoppm','-singlefile','-r','254','-png',str(pdf),str(tmp_path/'print')], check=True)
    image = cv2.imread(str(tmp_path/'print.png'))
    assert np.allclose(image.shape[:2], [2100,2970], atol=1)
    ids, uv = detect(image)
    assert sorted(ids) == list(range(24))
    assert np.max(abs(np.array(uv) - XY[ids]*10000 - [260,170])) < 1
    result = fit(session(image))
    print(result['samples'][-3:])
    assert result['passed']
    t = np.array(result['base_from_color_optical'])
    print('camera translation error mm', np.linalg.norm(t[:3,3]-BC[:3,3])*1000)
    assert np.linalg.norm(t[:3,3]-BC[:3,3]) < .005
    assert Rotation.from_matrix(t[:3,:3].T @ BC[:3,:3]).magnitude() < .01


def test_holdout(tmp_path):
    data = session()
    original = fit(data)
    assert np.allclose(original['base_from_color_optical'], BC, atol=1e-7)
    last = data['samples'][-1]
    last['tl_tr_bl_mm'] = (np.array(last['tl_tr_bl_mm']) + [0,40,0]).tolist()
    failed = fit(data)
    assert not failed['passed']
    assert failed['base_from_color_optical'] == original['base_from_color_optical']
    path = tmp_path/'failed.json'
    path.write_text(json.dumps(failed))
    with pytest.raises(ValueError):
        load(path)
    data['samples'][1] = data['samples'][0]
    with pytest.raises(ValueError):
        fit(data)


def observation(cal):
    obj = np.eye(4)
    obj[:3,3] = [.05, .04, .72]
    return dict(frame='color_optical', algorithm='registration', frame_id=10, sensor_times={'color_ms': 1},
                camera_serial='test', color_profile=cal['color_profile'],
                poses=[dict(translation_vector_m=obj[:3,3].tolist(), transform_matrix=obj.tolist(),
                            orientation_valid=True), dict(translation_vector_m=[0,0,1], orientation_valid=False)])


def test_conversion():
    cal = fit(session())
    obs = observation(cal)
    original = copy.deepcopy(obs)
    out = convert(obs, cal)
    assert original == obs and out['sensor_times'] == obs['sensor_times']
    assert out['frame'] == 'base_link'
    assert np.allclose(out['poses'][0]['transform_matrix'], BC @ obs['poses'][0]['transform_matrix'])
    assert 'quaternion_xyzw' not in out['poses'][1]
    assert np.allclose(out['poses'][1]['translation_vector_m'], BC[:3,2]+BC[:3,3])
    assert convert(dict(obs, poses=[]), cal)['poses'] == []
    for change in (dict(camera_serial='wrong'), dict(color_profile=[1]*11), dict(frame='base_link')):
        with pytest.raises(ValueError):
            convert(dict(obs, **change), cal)
    obs['poses'][0]['transform_matrix'][0][0] = -1
    with pytest.raises(ValueError):
        convert(obs, cal)


def test_ros():
    import rclpy
    from std_msgs.msg import String
    from publish import publish
    cal = fit(session())
    obs = observation(cal)
    rclpy.init()
    node = rclpy.create_node('test_br_color_calibration')
    got = []
    node.create_subscription(String, '/br/vision/game1_base', lambda msg: got.append(json.loads(msg.data)), 1)

    def frames():
        deadline = time.monotonic()+3
        while time.monotonic() < deadline and not got:
            yield json.dumps(obs)
            rclpy.spin_once(node, timeout_sec=.02)
    try:
        publish(node, frames(), cal)
        assert got and got[0] == convert(obs, cal)
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_csv_roundtrip(tmp_path):
    import csv
    from calibrate import solve
    data = session()
    with (tmp_path/'survey.csv').open('w', newline='') as stream:
        writer = csv.writer(stream)
        writer.writerow(['image'] + [p+'_'+axis+'_mm' for p in ('TL','TR','BL') for axis in 'xyz'])
        for row in data['samples']:
            writer.writerow([row['image'], *np.array(row.pop('tl_tr_bl_mm')).flatten()])
    (tmp_path/'samples.json').write_text(json.dumps(data))
    solve(tmp_path)
    assert np.allclose(load(tmp_path/'result.json')['base_from_color_optical'], BC, atol=1e-7)
    with pytest.raises(ValueError):
        solve(tmp_path)


def test_cube_statistics():
    from validate_cube import summarize
    pose = dict(translation_vector_m=[.8,.004,.103], mask_source='yolo')
    frame = dict(frame='base_link', poses=[pose], segmentation_reused=False)
    result = summarize([frame, dict(frame, poses=[]), dict(frame, poses=[pose,pose])], [800,1,100])
    assert result['valid_ratio'] == 1/3 and result['fresh_yolo'] == 1
    assert result['p95_xy_mm'] == 3 and result['p95_abs_z_mm'] == 3


def test_cube_cli():
    import rclpy
    import sys
    from std_msgs.msg import String
    rclpy.init()
    node = rclpy.create_node('br_stat_fixture')
    pub = node.create_publisher(String, '/br/vision/game1_base', 1)
    proc = subprocess.Popen([sys.executable, str(Path(__file__).with_name('validate_cube.py'))],
                            stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True)
    try:
        proc.stdin.write('650 0 100\n')
        proc.stdin.flush()
        for i in range(250):
            if proc.poll() is not None:
                break
            data = dict(frame='base_link', frame_id=i, poses=[dict(translation_vector_m=[.653,.004,.1])])
            pub.publish(String(data=json.dumps(data)))
            time.sleep(.025)
        output = proc.communicate(timeout=3)[0]
        assert proc.returncode == 0 and '"p95_xy_mm": 5.0' in output
    finally:
        if proc.poll() is None:
            proc.kill()
            proc.wait()
        node.destroy_node()
        rclpy.shutdown()
