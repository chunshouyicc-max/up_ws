"""Stationary synthetic MID-360 messages, no hardware."""
import os
import time
import rclpy
import signal
import subprocess
import tempfile
from pathlib import Path
from livox_ros_driver2.msg import CustomMsg, CustomPoint
from sensor_msgs.msg import Imu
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
points=[]
for i in range(3600):
    j=i//6
    points.append(CustomPoint(x=2.0,y=(j%30-15)*.12,z=(j//30-10)*.12,offset_time=i*27000,reflectivity=30))
packet=CustomMsg(points=points,point_num=len(points))
acc=Imu()
acc.linear_acceleration.z=1.
proc=subprocess.Popen(['ros2','launch','br_bringup','br.launch.py','mode:=mapping'],start_new_session=True)
try:
    assert save.wait_for_service(timeout_sec=12)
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
