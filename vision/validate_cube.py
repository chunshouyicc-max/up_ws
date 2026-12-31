"""Static single-cube check. No command publisher."""
import json
import time

import numpy as np

from extrinsic import array, require


def summarize(frames, reference):
    valid, fresh = [], 0
    for msg in frames:
        require(msg['frame'] == 'base_link', '需要底盘坐标系')
        if len(msg['poses']) != 1:
            continue
        pose = msg['poses'][0]
        valid.append(array(pose['translation_vector_m'], (3,))*1000)
        if pose.get('mask_source') == 'yolo' and not msg.get('segmentation_reused', True):
            fresh += 1
    require(valid, '没有单目标有效帧，请检查视野、深度和目标数量')
    delta = np.array(valid) - reference
    xy = np.linalg.norm(delta[:, :2], axis=1)
    return dict(total=len(frames), valid=len(valid), fresh_yolo=fresh,
                valid_ratio=len(valid)/len(frames), bias_mm=delta.mean(0).tolist(),
                std_mm=delta.std(0).tolist(), mean_xy_mm=float(xy.mean()),
                p95_xy_mm=float(np.percentile(xy, 95)),
                p95_abs_z_mm=float(np.percentile(abs(delta[:, 2]), 95)))


def main():
    import rclpy
    from std_msgs.msg import String
    ref = array(input('实测方块中心 base_link X Y Z，毫米，空格分隔 > ').split(), (3,))
    rclpy.init()
    node = rclpy.create_node('br_check_cube')
    frames = {}
    publishers = set()

    def on_frame(message):
        sources = node.get_publishers_info_by_topic('/br/vision/game1_base')
        require(len(sources) == 1, '需要一个视觉发布源')
        publishers.add(bytes(sources[0].endpoint_gid))
        row = json.loads(message.data)
        frames[row['frame_id']] = row

    node.create_subscription(String, '/br/vision/game1_base', on_frame, 1)
    try:
        deadline = time.monotonic() + 20
        while len(frames) < 60 and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.2)
        require(len(frames) == 60, f'20 秒只收到 {len(frames)} 个不同帧，请检查话题和外参')
        require(len(publishers) == 1, '存在多个视觉发布源')
        print(json.dumps(summarize(frames.values(), ref), indent=2))
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
