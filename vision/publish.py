"""Publish original game_1 observations. No TF, target selection or actuator commands."""
import json
import subprocess
import sys

import rclpy
from std_msgs.msg import String


def publish(node, stream):
    pub = node.create_publisher(String, '/br/vision/game1', 1)
    for line in stream:
        if not rclpy.ok():
            break
        result = json.loads(line)
        if result['frame'] != 'color_optical' or result['algorithm'] != 'registration':
            raise ValueError('Unexpected game_1 observation')
        pub.publish(String(data=line.strip()))


def main():
    rclpy.init()
    node = rclpy.create_node('br_game1_yolo')
    try:
        with subprocess.Popen([sys.argv[1], '--root', sys.argv[2], '--yolo', '--headless'],
                              stdout=subprocess.PIPE, text=True) as process:
            try:
                publish(node, process.stdout)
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
