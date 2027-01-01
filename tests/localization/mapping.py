"""Stationary synthetic MID-360 messages, no hardware."""
import os
import shutil
import yaml
import time
import rclpy
import signal
import subprocess
import tempfile
from pathlib import Path
from livox_ros_driver2.msg import CustomMsg, CustomPoint
from sensor_msgs.msg import Imu, PointCloud2
from sensor_msgs_py.point_cloud2 import read_points_numpy
import numpy as np
from interface.srv import SaveMaps
from tf2_ros import Buffer,TransformListener

assert os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE']=='LOCALHOST'
assert int(os.environ['ROS_DOMAIN_ID'])>=100
rclpy.init()
node=rclpy.create_node('mapping_test')
buf=Buffer()
listener=TransformListener(buf,node)
lidar=node.create_publisher(CustomMsg,'/livox/lidar',10)
imu=node.create_publisher(Imu,'/livox/imu',10)
save=node.create_client(SaveMaps,'/pgo/save_maps')
dense = []
sparse = []
node.create_subscription(PointCloud2,'/fastlio2/navigation_cloud',dense.append,2)
node.create_subscription(PointCloud2,'/fastlio2/body_cloud',sparse.append,2)
points=[]
for i in range(3600):
    j=i//6
    points.append(CustomPoint(x=2.0,y=(j%30-15)*.12,z=(j//30-10)*.12,offset_time=i*27000,reflectivity=30))
# A valid close return skipped by the SLAM stride, plus invalid/tagged samples.
points[13].x,points[13].y,points[13].z = .20,.10,.05
points[14].x = float('nan')
points[15].tag = 0x30
packet=CustomMsg(points=points,point_num=len(points))
acc=Imu()
acc.linear_acceleration.z=1.
bag_cache = Path(os.environ['UP_WS'])/'log'/'bag-tests'
bag_cache.mkdir(parents=True, exist_ok=True)
bag_root = tempfile.TemporaryDirectory(dir=bag_cache)
root=Path(bag_root.name)
shutil.copytree(Path(os.environ['UP_WS'])/'field',root/'field')
proc=subprocess.Popen(['ros2','launch','br_bringup','br.launch.py','mode:=mapping'],start_new_session=True, env=dict(os.environ,UP_WS=str(root),BR_RECORD_MAP='1'))
try:
    assert save.wait_for_service(timeout_sec=12)
    deadline=time.monotonic()+10
    while min(lidar.get_subscription_count(),imu.get_subscription_count())<2:
        assert time.monotonic()<deadline, 'bag recorder or LIO missing'
        rclpy.spin_once(node,timeout_sec=.05)
    start=node.get_clock().now().nanoseconds
    for i in range(400):
        stamp=rclpy.time.Time(nanoseconds=start+i*5000000).to_msg()
        acc.header.stamp=stamp
        imu.publish(acc)
        if i%20==0:
            packet.header.stamp=stamp
            lidar.publish(packet)
        rclpy.spin_once(node,timeout_sec=.005)
    for _ in range(100):
        rclpy.spin_once(node,timeout_sec=.005)
    print(buf.lookup_transform('map','base_link',rclpy.time.Time()).header)
    assert dense and sparse
    by_stamp = {(c.header.stamp.sec,c.header.stamp.nanosec):c for c in sparse}
    pairs = [(d, by_stamp[(d.header.stamp.sec,d.header.stamp.nanosec)]) for d in dense
             if (d.header.stamp.sec,d.header.stamp.nanosec) in by_stamp]
    assert pairs
    d, s = pairs[-1]
    assert d.header.frame_id == s.header.frame_id == 'body'
    assert d.width == 3593 and s.width == 600, (d.width,s.width)
    def xyz(c):
        return read_points_numpy(c,field_names=['x','y','z']).reshape(-1,3)
    assert np.isfinite(xyz(d)).all()
    assert np.linalg.norm(xyz(d),axis=1).min() < .3 < np.linalg.norm(xyz(s),axis=1).min()
    print('PASS MID-360 same stamp, dense near return, NaN/tag filtering and unchanged LIO stride')
    with tempfile.TemporaryDirectory() as folder:
        future=save.call_async(SaveMaps.Request(file_path=folder,save_patches=True))
        rclpy.spin_until_future_complete(node,future,timeout_sec=8)
        assert future.result().success and (Path(folder)/'map.pcd').stat().st_size>500
        print('PASS mapping, TF and save_maps')
finally:
    proc.send_signal(signal.SIGINT)
    try:
        proc.wait(timeout=10)
    except subprocess.TimeoutExpired:
        os.killpg(proc.pid,signal.SIGTERM)
    node.destroy_node()
    rclpy.try_shutdown()

meta,=root.glob('bags/school/*/metadata.yaml')
info=yaml.safe_load(meta.read_text())['rosbag2_bagfile_information']
counts={i['topic_metadata']['name']:i['message_count'] for i in info['topics_with_message_count']}
assert info['storage_identifier']=='mcap'
assert all(counts.get(t,0)>0 for t in ['/livox/lidar','/livox/imu','/fastlio2/lio_odom','/tf','/tf_static']),counts
print('PASS MCAP bag finalized',counts)
bag_root.cleanup()
