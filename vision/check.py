"""Run real ONNX inference without a camera, then verify ROS transport."""
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import time

import cv2
import numpy as np
import rclpy
from std_msgs.msg import String
from publish import publish


def solve(folder):
    output = subprocess.check_output([sys.argv[1], '--root', sys.argv[2], '--yolo',
                                      '--headless', '--source', 'rgbd', '--input', str(folder)],
                                     text=True)
    result = json.loads(output)
    assert result['algorithm'] == 'registration' and result['frame'] == 'color_optical'
    return result


with tempfile.TemporaryDirectory() as temp:
    path = Path(temp)
    meta = dict(depth_aligned_to='color', depth_unit='raw', depth_scale_m_per_unit=.001,
                color_intrinsics=dict(width=640, height=480, fx=600, fy=600, cx=320, cy=240))
    (path/'result.json').write_text(json.dumps(meta))
    assert cv2.imwrite(str(path/'rgb.png'), np.zeros((480, 640, 3), np.uint8))
    assert cv2.imwrite(str(path/'depth.png'), np.zeros((480, 640), np.uint16))
    result = solve(path)
    assert result['poses'] == []
    print('PASS ONNX CPU zero depth')
if sys.argv[3]:
    result = solve(sys.argv[3])
    assert any(p['mask_source'] == 'yolo' and np.isfinite(p['translation_vector_m']).all()
               for p in result['poses']), result
    print('PASS RGB-D YOLO', result['instances'], len(result['poses']))

rclpy.init()
node = rclpy.create_node('game1_transport_test')
received = []
node.create_subscription(String, '/br/vision/game1', lambda msg: received.append(json.loads(msg.data)), 1)


def messages():
    deadline = time.monotonic() + 3
    while time.monotonic() < deadline and not received:
        yield json.dumps(result)
        rclpy.spin_once(node, timeout_sec=.02)


try:
    publish(node, messages())
    assert received and received[0] == result
    print('PASS /br/vision/game1 JSON round trip')
finally:
    node.destroy_node()
    rclpy.shutdown()
