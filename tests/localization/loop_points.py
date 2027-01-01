"""Drive the real PGO and SaveMaps service with a synthetic closed path."""
import os
import signal
import subprocess
import tempfile
import time
from pathlib import Path

import numpy as np
import yaml
import rclpy
from nav_msgs.msg import Odometry
from tf2_msgs.msg import TFMessage
from std_msgs.msg import String, Header
from sensor_msgs_py.point_cloud2 import create_cloud
from sensor_msgs.msg import PointCloud2, PointField
from scipy.spatial.transform import Rotation
from interface.srv import SaveMaps, Waypoint
from br_bringup.geometry import extrinsics, export_points, pose

assert os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE']=='LOCALHOST'
assert int(os.environ['ROS_DOMAIN_ID'])>=100
root=Path(os.environ['UP_WS'])
ib,_=extrinsics(yaml.safe_load((root/'field/robot.yaml').read_text()),
                yaml.safe_load((root/'src/FASTLIO2_ROS2/fastlio2/config/lio.yaml').read_text()))
rclpy.init()
n=rclpy.create_node('test_points')
cloud=n.create_publisher(PointCloud2,'/fastlio2/body_cloud',10)
odom=n.create_publisher(Odometry,'/fastlio2/lio_odom',10)
mark=n.create_publisher(String,'/record_point',10)
save=n.create_client(SaveMaps,'/pgo/save_maps')
fields=[PointField(name=name,offset=i*4,datatype=7,count=1) for i,name in enumerate(['x','y','z','intensity'])]
rng=np.random.default_rng(103)
model=rng.uniform(-2,2,(2200,3))
proc=subprocess.Popen(['ros2','launch','br_bringup','br.launch.py','mode:=mapping'],start_new_session=True)


client=n.create_client(Waypoint,'/pgo/waypoint')


def mark_request(action,name):
    future=client.call_async(Waypoint.Request(action=action,name=name))
    rclpy.spin_until_future_complete(n,future,timeout_sec=3)
    return future.result()


def send(pos,offset,drift=0,delay=.13):
    stamp=rclpy.time.Time(nanoseconds=n.get_clock().now().nanoseconds-int(offset*1e9)).to_msg()
    points=model-pos+rng.normal(0,.001,model.shape)
    msg=create_cloud(Header(stamp=stamp,frame_id='body'),fields,
                     np.column_stack((points,np.ones(len(points)))).astype('f4'))
    od=Odometry(header=Header(stamp=stamp,frame_id='odom'),child_frame_id='body')
    od.pose.pose.orientation.w=1.
    od.pose.pose.position.x=float(pos[0]+drift)
    od.pose.pose.position.y=float(pos[1])
    odom.publish(od)
    cloud.publish(msg)
    if delay:
        time.sleep(delay)
    return stamp


map_stamps=[]
def collect_tf(msg):
    for tf in msg.transforms:
        if tf.header.frame_id=='map' and tf.child_frame_id=='odom':
            map_stamps.append(tf.header.stamp)


n.create_subscription(TFMessage,'/tf',collect_tf,100)
try:
    assert save.wait_for_service(timeout_sec=10)
    time.sleep(.6)
    for j in range(12):
        a=2*np.pi*j/12
        pos=np.array([2.4*(np.cos(a)-1),2.4*np.sin(a),0])
        send(pos,65 if j==0 else 12-j)
    send(pos+[.08,0.,0.],0)
    assert not mark_request('record','unstable').success
    for _ in range(6):
        send(pos+[.08,0.,0.],0)
    first = mark_request('record','stationary')
    assert first.success and first.keys[0] == 11 and first.scans[0] >= 4
    assert not mark_request('replace','absent').success
    status = mark_request('status','')
    geometry = mark_request('geometry','')
    assert len(geometry.trajectory)==12*16 and 0<len(geometry.map_xyz)<=180000
    assert status.key_count == 12 and not status.stationary_error
    assert len(status.current_pose) == 16 and status.loop_count == 0
    send(pos+[.16,0.,0.],0)
    refused = mark_request('replace','stationary')
    assert not refused.success and refused.poses == first.poses and refused.stamps == first.stamps
    for _ in range(6):
        send(pos+[.16,0.,0.],0)
    replaced = mark_request('replace','stationary')
    assert replaced.success and replaced.stamps[0] > first.stamps[0]
    assert list(replaced.names) == ['stationary']
    np.testing.assert_allclose(np.array(replaced.poses).reshape(4,4)[:3,3] -
                               np.array(first.poses).reshape(4,4)[:3,3], [.08,0.,0.], atol=1e-6)
    for _ in range(7):
        send(pos+[.08,0.,0.],0)
    print('PASS live status, failed replace retains anchor, successful replace')
    assert not mark_request('record','stationary').success
    assert 'stationary' in mark_request('list','').names
    assert mark_request('delete','stationary').success
    assert mark_request('record','B').success
    mark.publish(String(data='legacy'))
    time.sleep(.15)
    send(np.zeros(3),0,.03)
    time.sleep(.4)
    with tempfile.TemporaryDirectory() as tmp:
        path=Path(tmp)
        def snapshot():
            future=save.call_async(SaveMaps.Request(file_path=tmp,save_patches=True))
            rclpy.spin_until_future_complete(n,future,timeout_sec=10)
            return future.result()
        assert snapshot().success
        data=yaml.safe_load((path/'waypoints.yaml').read_text())
        assert data['loop_count']==1, data
        assert set(data['points']) == {'B','legacy'}
        b=data['points']['B']
        details=mark_request('list','')
        snap=mark_request('geometry','')
        assert snap.loop_count == 1 and len(snap.map_xyz)>0
        assert snap.trajectory[11*16:12*16] != geometry.trajectory[11*16:12*16]
        idx=list(details.names).index('B')
        assert details.loop_count == 1 and details.scans[idx] == b['scans']
        np.testing.assert_allclose(np.array(details.poses).reshape(-1,4,4)[idx], b['map_from_base'])
        assert details.stationary_error
        assert not mark_request('replace','B').success
        assert b['keyframe']==11,b
        key=np.eye(4)
        row=(path/'poses.txt').read_text().splitlines()[11].split()
        key[:3,3]=row[1:4]
        key[:3,:3]=Rotation.from_quat(row[5:8]+[row[4]]).as_matrix()
        rel=pose([.08,0,0,0,0,0])@ib
        np.testing.assert_allclose(b['key_from_base'],rel,atol=1e-7)
        np.testing.assert_allclose(b['map_from_base'],key@rel,atol=1e-7)
        change=np.linalg.norm(key[:3,3]-pos)
        assert change>.001,change
        export_points(path,np.eye(4))
        assert (path/'field_points.json').is_file()
        assert not snapshot().success
        print('PASS corrected point B, keyframe 11, change (m)',change)
    # Several synchronized scans may arrive before the next 50 ms PGO tick.
    burst=[send(np.zeros(3),0,.03,delay=0) for _ in range(6)]
    deadline=time.monotonic()+3
    while time.monotonic()<deadline and burst[-1] not in map_stamps:
        rclpy.spin_once(n,timeout_sec=.05)
    assert map_stamps[-len(burst):]==burst, (burst,map_stamps[-len(burst):])
    print('PASS ordered map TF for every scan in a burst')
finally:
    proc.send_signal(signal.SIGINT)
    try:
        proc.wait(timeout=10)
    except subprocess.TimeoutExpired:
        os.killpg(proc.pid,signal.SIGTERM)
    n.destroy_node()
    rclpy.try_shutdown()
