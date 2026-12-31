"""Publish original game_1 observations. No TF, target selection or actuator commands."""
import json
import os
from extrinsic import convert, load
import subprocess
import sys

import rclpy
from std_msgs.msg import String


def publish(node, stream, calibration=None):
    base = node.create_publisher(String, '/br/vision/game1_base', 1) if calibration else None
    pub = node.create_publisher(String, '/br/vision/game1', 1)
    for line in stream:
        if not rclpy.ok():
            break
        result = json.loads(line)
        if result['frame'] != 'color_optical' or result['algorithm'] != 'registration':
            raise ValueError('Unexpected game_1 observation')
        pub.publish(String(data=line.strip()))
        if base is not None:
            transformed = convert(result, calibration)
            base.publish(String(data=json.dumps(transformed, allow_nan=False)))


def main():
    path = os.environ.get('BR_COLOR_CALIB')
    calibration = load(path) if path else None
    rclpy.init()
    node = rclpy.create_node('br_game1_yolo')
    try:
        with subprocess.Popen([sys.argv[1], '--root', sys.argv[2], '--yolo', '--headless'],
                              stdout=subprocess.PIPE, text=True) as process:
            try:
                publish(node, process.stdout, calibration)
                if process.wait():
                    raise SystemExit('game_1_camera 异常退出，请检查设备及模型')
            finally:
                if process.poll() is None:
                    process.terminate()
                    try:
                        process.wait(timeout=2)
                    except subprocess.TimeoutExpired:
                        process.kill()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
