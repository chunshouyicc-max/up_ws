from pathlib import Path
import os, sys, subprocess, tempfile, time, signal
import yaml, json
from dataclasses import asdict
import numpy as np
from w5500_bench import config
from br_bringup.mechanism import Feedback
from std_msgs.msg import String
from livox_ros_driver2.msg import CustomMsg, CustomPoint
from sensor_msgs.msg import Imu, PointCloud2

import rclpy, shutil
from interface.srv import SaveMaps

assert os.environ["ROS_AUTOMATIC_DISCOVERY_RANGE"] == "LOCALHOST"
assert int(os.environ["ROS_DOMAIN_ID"]) >= 100
rclpy.init()
node = rclpy.create_node("mapping_test")


lidar = node.create_publisher(CustomMsg, "/livox/lidar", 10)
imu = node.create_publisher(Imu, "/livox/imu", 10)
save = node.create_client(SaveMaps, "/pgo/save_maps")
dense = []
sparse = []
node.create_subscription(PointCloud2, "/fastlio2/navigation_cloud", dense.append, 2)
node.create_subscription(PointCloud2, "/fastlio2/body_cloud", sparse.append, 2)
points = []
for i in range(3600):
    j = i // 6
    points.append(
        CustomPoint(
            x=2.0,
            y=(j % 30 - 15) * 0.12,
            z=(j // 30 - 10) * 0.12,
            offset_time=i * 27000,
            reflectivity=30,
        )
    )
# Include a close return and a deliberately invalid tag.
points[13].x, points[13].y, points[13].z = 0.20, 0.10, 0.05

points[15].tag = 0x30
packet = CustomMsg(points=points, point_num=len(points))
acc = Imu()
acc.linear_acceleration.z = 1.0
bag_cache = Path(os.environ["UP_WS"]) / "log" / "bag-tests"
bag_cache.mkdir(parents=True, exist_ok=True)
bag_root = tempfile.TemporaryDirectory(dir=bag_cache)
root = Path(bag_root.name)
shutil.copytree(Path(os.environ["UP_WS"]) / "field", root / "field")
cfg = config(Path(os.environ["UP_WS"]))
cfg.update(sensor_carriage="fixed")
(root / "field/mechanism.yaml").write_text(yaml.safe_dump(cfg))
pub = node.create_publisher(String, "/br/mechanism/feedback", 10)
env = dict(os.environ, UP_WS=str(root), BR_FILTER_REPLAY="1")
procs = [
    subprocess.Popen(cmd, env=env, start_new_session=True)
    for cmd in [
        ["ros2", "launch", "br_bringup", "br.launch.py", "mode:=mapping", "sensor:=false"],
        [sys.executable, "-m", "br_bringup.mechanism_node"],
    ]
]
try:
    assert save.wait_for_service(timeout_sec=12)
    time.sleep(1.0)

    def tick():
        t = time.time()
        st = rclpy.time.Time(nanoseconds=int((t - 0.01) * 1e9)).to_msg()
        acc.header.stamp = st
        imu.publish(acc)
        sample = Feedback(t - 0.005, (0.0,) * 5 + (-0.201, 0.0, 0.0, 0.2, 0.4), 1, 7, 0)
        pub.publish(String(data=json.dumps(asdict(sample))))
        rclpy.spin_once(node, timeout_sec=0.001)

    # Replace one on-stride sample with a known self return.
    from br_bringup.geometry import pose
    from br_bringup.mechanism import geometry

    bl = pose(yaml.safe_load((root / "field/robot.yaml").read_text())["base_from_lidar"])
    sky = geometry(cfg, Feedback(0, (0.0,) * 5 + (-0.201, 0.0, 0.0, 0.2, 0.4), 1, 7, 0))[0][
        "sky_center"
    ]
    xyz = (np.linalg.inv(bl) @ sky)[:3, 3]
    uncertain = []
    node.create_subscription(CustomMsg, "/br/lidar/uncertain", uncertain.append, 2)
    for _ in range(16):
        tick()
        time.sleep(0.005)
    packet.points[6].x, packet.points[6].y, packet.points[6].z = map(float, xyz)
    for i in range(640):
        if i % 20 == 0:
            start = time.time()
        tick()
        if i % 20 == 19:
            packet.header.stamp = rclpy.time.Time(nanoseconds=int((start - 0.014) * 1e9)).to_msg()
            lidar.publish(packet)
        time.sleep(0.0045)
    print("counts", len(sparse), len(dense))
    assert dense and sparse and not uncertain
    assert all(m.width == 599 for m in sparse)
    assert all(m.width == 3593 for m in dense)
    print(
        "PASS filtered lidar -> FASTLIO2 -> navigation cloud + body cloud",
        dense[-1].width,
        sparse[-1].width,
    )
finally:
    for p in procs:
        p.send_signal(signal.SIGINT)
    codes = [p.wait(timeout=10) for p in procs]
    node.destroy_node()
    rclpy.shutdown()
    bag_root.cleanup()
    assert codes == [0, 0], codes
