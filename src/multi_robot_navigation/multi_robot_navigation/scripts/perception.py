"""Dedicated sensor callbacks. Camera data never substitutes for lidar freshness."""
import json
import os
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import Header, String
from tf2_ros import Buffer, TransformListener, TransformException

from multi_robot_navigation.core.cloud import xyz_array, clean, classify, self_masks


def matrix(msg):
    p,q = msg.transform.translation,msg.transform.rotation
    m = np.eye(4)
    m[:3,:3] = Rotation.from_quat([q.x,q.y,q.z,q.w]).as_matrix()
    m[:3,3] = [p.x,p.y,p.z]
    if not np.isfinite(m).all():
        raise ValueError('invalid optical alignment')
    return m


def make_cloud(points, stamp):
    points = np.ascontiguousarray(points,dtype='<f4')
    return PointCloud2(header=Header(stamp=stamp,frame_id='base_link'),width=len(points),
                       height=1,point_step=16,row_step=len(points)*16,is_dense=True,
                       fields=[PointField(name=name,offset=i*4,datatype=PointField.FLOAT32,count=1)
                               for i,name in enumerate(('x','y','z','intensity'))],
                       data=points.tobytes())


class Perception(Node):
    def __init__(self):
        super().__init__('br_perception')
        self.extrinsic = np.array(self.declare_parameter('base_from_imu',np.eye(4).flatten().tolist()).value).reshape(4,4)
        self.depth = None
        self.masks = self_masks(json.loads(os.getenv('BR_SELF_MASKS','[]')))
        self.camera = json.loads(os.getenv('BR_DEPTH_CLOUD','null'))
        if self.camera:
            self.tf = Buffer()
            self.listener = TransformListener(self.tf,self)
            self.create_subscription(PointCloud2,self.camera['topic'],self.cache_depth,
                                     QoSProfile(depth=1,reliability=ReliabilityPolicy.BEST_EFFORT))
        self.publisher = self.create_publisher(PointCloud2,'/br/nav_cloud',1)
        self.diag = self.create_publisher(String,'/br/perception/status',1)
        self.create_subscription(PointCloud2,'/fastlio2/navigation_cloud',self.process,1)
        self.last = -1
        self.last_log = -1.

    def cache_depth(self,msg):
        if msg.header.frame_id == self.camera['frame']:
            self.depth = msg
        else:
            self.depth = None
            self.get_logger().warning(f'相机坐标系不符 {msg.header.frame_id}',throttle_duration_sec=2.)

    def depth_at(self, stamp):
        if self.depth is None:
            return None
        msg = self.depth
        source = Time.from_msg(msg.header.stamp)
        if abs((stamp-source).nanoseconds) > 80000000:
            return None
        base = np.array(self.camera['matrix'])
        if source != stamp:
            tf = self.tf.lookup_transform_full('base_link',stamp,'base_link',source,'odom')
            base = matrix(tf) @ base
        return clean(xyz_array(msg),base,optical=True,masks=self.masks)

    def process(self,msg):
        begin = time.monotonic()
        stamp = Time.from_msg(msg.header.stamp)
        age = (self.get_clock().now()-stamp).nanoseconds
        if not -50000000 <= age <= 350000000 or stamp.nanoseconds <= self.last:
            return
        try:
            if msg.header.frame_id != 'body':
                raise ValueError('expected body frame')
            points = clean(xyz_array(msg),self.extrinsic,masks=self.masks)
            if not len(points):
                raise ValueError('no lidar points')
            try:
                depth = self.depth_at(stamp)
            except (TransformException,ValueError) as exc:
                self.get_logger().warning(f'跳过深度帧 {exc}',throttle_duration_sec=2.)
                depth = None
            result,plane = classify(points,depth)
            self.last = stamp.nanoseconds
            self.publisher.publish(make_cloud(result,msg.header.stamp))
            if time.monotonic()-self.last_log > .5:
                self.last_log = time.monotonic()
                counts = np.bincount(result[:,3].astype(int),minlength=3)
                self.diag.publish(String(data=f'lidar={len(points)} depth={0 if depth is None else len(depth)} '
                    f'fit={plane is not None} floor={counts[0]} solid={counts[1]} lower={counts[2]} '
                    f'compute_ms={(time.monotonic()-begin)*1e3:.1f} input_age_ms={age*1e-6:.1f}'))
        except (ValueError,np.linalg.LinAlgError) as exc:
            self.get_logger().error(f'导航点云拒绝 {exc}',throttle_duration_sec=1.)


def main():
    rclpy.init()
    node = Perception()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt,rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
