"""Fixed camera extrinsic and per-frame game_1 conversion. Lengths are metres."""
import json
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation


def require(condition, message):
    if not condition:
        raise ValueError(message)


def array(values, shape):
    x = np.asarray(values, dtype=float)
    require(x.shape == shape and np.isfinite(x).all(), f'需要有限数值，形状 {shape}')
    return x


def rigid(values):
    m = array(values, (4, 4))
    r = m[:3, :3]
    require(np.allclose(m[3], [0, 0, 0, 1]) and np.linalg.det(r) > 0 and
            np.allclose(r.T @ r, np.eye(3), atol=1e-5), '无效刚体变换')
    return m


def load(path):
    data = json.loads(Path(path).read_text())
    require(data['passed'] is True and data['parent'] == 'base_link'
            and data['child'] == 'color_optical' and data['camera_serial'],
            '外参未通过验收或坐标系错误')
    rigid(data['base_from_color_optical'])
    array(data['color_profile'], (11,))
    return data


def convert(frame, cal):
    require(frame['frame'] == 'color_optical' and frame['algorithm'] == 'registration',
            '仅接受 game_1 彩色光学系观测')
    require(frame.get('camera_serial') and frame['camera_serial'] == cal['camera_serial']
            and np.allclose(array(frame['color_profile'], (11,)), cal['color_profile'],
                            rtol=1e-6, atol=1e-8), '相机序列号或彩色内参与标定不匹配')
    t = rigid(cal['base_from_color_optical'])
    output = {k: frame[k] for k in ('frame_id', 'sensor_times', 'host_rx_unix_ms',
              'rx_to_pose_ms', 'segmentation_reused', 'camera_serial', 'instances') if k in frame}
    output.update(frame='base_link', source_frame='color_optical', poses=[])
    for i, pose in enumerate(frame['poses']):
        xyz = array(pose['translation_vector_m'], (3,))
        require(xyz[2] > 0 and isinstance(pose['orientation_valid'], bool), '无效观测')
        item = {k: pose[k] for k in ('orientation_valid', 'mask_source', 'confidence',
                'mask_iou', 'depth_rmse_m', 'stationary_locked', 'pose_smoothed',
                'pose_update_mode') if k in pose}
        item['source_index'] = i
        item['translation_vector_m'] = (t[:3, :3] @ xyz + t[:3, 3]).tolist()
        if pose['orientation_valid']:
            obj = rigid(pose['transform_matrix'])
            require(np.allclose(obj[:3, 3], xyz, atol=1e-6), '矩阵和中心不一致')
            result = t @ obj
            item['transform_matrix'] = result.tolist()
            item['quaternion_xyzw'] = Rotation.from_matrix(result[:3, :3]).as_quat().tolist()
        output['poses'].append(item)
    return output


if __name__ == '__main__':
    import os
    import sys
    path = os.environ.get('BR_COLOR_CALIB')
    require(path, '请先设置 BR_COLOR_CALIB')
    print(json.dumps(convert(json.load(sys.stdin), load(path)), allow_nan=False))
