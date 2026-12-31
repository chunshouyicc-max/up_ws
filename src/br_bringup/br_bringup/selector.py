"""Select a single map authority before motion. Never re-anchor while driving."""
import math
import time
import numpy as np
from scipy.spatial.transform import Rotation
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from geometry_msgs.msg import TransformStamped, PoseStamped
from nav_msgs.msg import Odometry
from tf2_msgs.msg import TFMessage
from tf2_ros import TransformBroadcaster, StaticTransformBroadcaster
from std_msgs.msg import Bool, String
from interface.srv import Relocalize
from .geometry import pose, xyzrpy


def matrix(t, q):
    m = np.eye(4)
    m[:3, 3] = t.x, t.y, t.z
    m[:3, :3] = Rotation.from_quat([q.x, q.y, q.z, q.w]).as_matrix()
    if not np.isfinite(m).all():
        raise ValueError('Invalid transform')
    return m


def close(a, b, distance, degrees):
    angle = Rotation.from_matrix(a[:3,:3].T @ b[:3,:3]).magnitude()
    return np.linalg.norm(a[:3,3]-b[:3,3]) <= distance and angle <= math.radians(degrees)


def stamp_id(stamp):
    return stamp.sec*10**9 + stamp.nanosec


class Selector(Node):
    def __init__(self):
        super().__init__('field_selector')
        def param(key, default):
            return self.declare_parameter(key, default).value
        self.mode = param('mode', 'auto')
        self.managed = param('managed', False)
        self.wide_retry = param('wide_retry',False) and self.managed and self.mode=='localization'
        self.recovery = None
        self.recovery_attempted = False
        self.last_fix = self.last_correction = self.last_match = None
        self.confirmed_ns = -1
        self.timeout = param('timeout', 5.0)
        self.pcd = param('pcd', '')
        self.f_m = pose(param('alignment', [0.0]*6))
        self.f_b = pose(param('start_pose', [0.0]*6))
        self.i_b = pose(param('body_from_base', [0.0]*6))
        self.tx = TransformBroadcaster(self)
        self.static = StaticTransformBroadcaster(self)
        self.status = self.create_publisher(String,'/br/position_source',
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.source = None
        self.poses = {}
        self.pending = {}
        self.first = None
        self.first_stamp = None
        self.last_stamp = -1
        self.deadline = None
        self.request = None
        self.matches = 0
        self.try_map = bool(self.pcd)
        self.client = self.create_client(Relocalize, '/localizer/relocalize')
        self.create_subscription(Odometry, '/fastlio2/lio_odom', self.odom, 10)
        self.create_subscription(Bool, '/localizer/match_status', self.match, 5)
        if self.managed:
            self.create_subscription(PoseStamped, '/localizer/matched_pose', self.confirmed, 5)
        for key in ('slam','localization'):
            self.create_subscription(TFMessage, '/br/'+key+'_tf',
                                     lambda msg, k=key: self.candidate(k,msg), 10)
        self.create_timer(0.05, self.tick)
        self.report('waiting')

    def report(self, value):
        self.status.publish(String(data=value))
        self.get_logger().info('Position source: '+value)

    def fail(self, reason):
        self.get_logger().error(reason)
        self.source = 'blocked'
        self.report('blocked')

    def agrees_with_anchor(self, measured):
        wide = self.wide_retry and not self.recovery_attempted
        return close(self.f_b, measured, .33 if wide else .20, 22 if wide else 10)

    def confirmed(self, msg):
        # Count only distinct, fresh ICP solutions, never propagated TF samples.
        ns = stamp_id(msg.header.stamp)
        if (self.request is None or msg.header.frame_id != 'map' or
                not self.fresh(ns) or ns <= max(self.confirmed_ns, self.request_ns)):
            return
        try:
            measured = self.f_m @ matrix(msg.pose.position,msg.pose.orientation) @ self.i_b
        except ValueError:
            self.fail('Invalid ICP pose')
            return
        if self.source is None:
            if (not self.agrees_with_anchor(measured) or
                    self.last_match is not None and not close(self.last_match, measured, .05, 4)):
                self.fail('Inconsistent stationary ICP solutions')
                return
            self.last_match = measured
        self.confirmed_ns = ns
        self.matches += 1
        self.tick()

    def match(self, msg):
        if not self.try_map or self.request is None:
            return
        if msg.data:
            if not self.managed:
                self.matches += 1
            return
        if self.source == 'localization':
            self.fail('Map tracking lost; no in-motion re-anchoring')
            if (self.managed and not self.recovery_attempted and self.last_fix is not None
                    and self.fresh(self.last_fix[0])):
                self.recovery_attempted = True
                self.recovery = (time.monotonic(), self.last_fix)
                self.poses.clear()
        elif self.source is None:
            self.fallback('ICP rejected initial pose')
            self.tick()

    def fallback(self, reason):
        if self.mode == 'localization':
            self.fail(reason)
            return
        self.get_logger().warning(reason+'; using fixed-start SLAM')
        self.try_map = False

    def fresh(self, ns):
        return -50000000 <= self.get_clock().now().nanoseconds-ns < 350000000

    def odom(self,msg):
        if ((self.source and not self.managed) or msg.header.frame_id != 'odom'
                or msg.child_frame_id != 'body'):
            return
        ns = stamp_id(msg.header.stamp)
        if not self.fresh(ns) or ns <= self.last_stamp:
            return
        self.last_stamp = ns
        p = msg.pose.pose
        try:
            current = matrix(p.position,p.orientation) @ self.i_b
        except ValueError:
            self.fail('Invalid initial pose')
            return
        if self.source:
            self.poses[ns] = current
            while len(self.poses) > 64:
                self.poses.pop(next(iter(self.poses)))
            if self.last_correction is not None and ns == self.sent:
                self.remember(self.last_correction, ns)
            if self.recovery is not None:
                self.recover_stationary(ns, current)
            return
        if self.first is None:
            self.first, self.first_stamp = current, ns
        if not close(self.first,current,0.05,4):
            self.fail('Moved during initialization; restart at the configured pose')
            return
        self.poses[ns] = current
        while len(self.poses)>64:
            self.poses.pop(next(iter(self.poses)))
        self.tick()

    def recover_stationary(self, ns, current):
        # One local attempt after map loss. Never infer a new zone from a stale
        # anchor. Carrying requires a separate, fresh session at a surveyed pose.
        start, (last_ns, old_odom, field_base) = self.recovery
        if (time.monotonic() - start > 3.0 or not close(old_odom, current, .04, 3)
                or ns-last_ns > (time.monotonic()-start+.35)*1e9
                or ns-(list(self.poses)[-2] if len(self.poses)>1 else last_ns) > 350000000
                or any(not close(p, current, .02, 2) for p in self.poses.values())):
            self.recovery = None
            self.fail('Local recovery unsafe; reset at surveyed retry zone')
            return
        first = next(iter(self.poses))
        if (len(self.poses) < 5 or ns - first < 600000000 or time.monotonic()-start < .6):
            return
        self.f_b = field_base @ np.linalg.inv(old_odom) @ current
        self.first, self.first_stamp = self.poses[first], first
        self.source = self.recovery = self.request = self.deadline = None
        self.pending.clear()
        self.matches = 0
        self.last_match = self.last_correction = None
        self.report('reacquiring')
        self.tick()

    def remember(self, tf, ns):
        if self.managed:
            self.last_correction = tf
            try:
                correction = matrix(tf.transform.translation, tf.transform.rotation)
            except ValueError:
                self.fail('Invalid correction')
                return False
            if ns in self.poses:
                self.last_fix = ns, self.poses[ns], self.f_m @ correction @ self.poses[ns]
        return True

    def candidate(self,key,msg):
        for t in msg.transforms:
            ns = stamp_id(t.header.stamp)
            if (t.header.frame_id,t.child_frame_id) != ('map','odom') or not self.fresh(ns):
                continue
            if self.source == key:
                if ns > self.sent and self.remember(t, ns):
                    self.tx.sendTransform(t)
                    self.sent = ns
            elif not self.source:
                self.pending[key] = t
                self.tick()

    def tick(self):
        if self.source or len(self.poses)<3 or not self.fresh(self.last_stamp):
            return
        if self.last_stamp-self.first_stamp < 150000000:
            return
        if self.deadline is None:
            self.deadline = time.monotonic()+self.timeout
        if self.try_map:
            if time.monotonic() >= self.deadline:
                self.fallback('ICP startup timed out')
            elif self.request is None and self.client.service_is_ready():
                req = Relocalize.Request(pcd_path=self.pcd)
                init = np.linalg.inv(self.f_m) @ self.f_b @ np.linalg.inv(self.i_b)
                req.x,req.y,req.z,req.roll,req.pitch,req.yaw = xyzrpy(init)
                self.request_ns = self.get_clock().now().nanoseconds
                self.request = self.client.call_async(req)
            elif self.request is not None and self.request.done():
                if self.request.exception() or not self.request.result().success:
                    self.fallback('Map load rejected')
            if self.source:
                return
            if self.try_map and (self.request is None or not self.request.done()):
                return
        if self.try_map and self.matches < 2:
            return
        if self.mode == 'odom':
            # Unmapped and loop-free. This transform encodes only the known
            # physical fixture, so a misplaced robot cannot correct itself.
            key = 'odom'
            t = TransformStamped()
            t.header.frame_id,t.child_frame_id = 'map','odom'
            t.header.stamp = self.get_clock().now().to_msg()
            t.header.stamp.sec,t.header.stamp.nanosec = divmod(self.last_stamp,10**9)
            t.transform.rotation.w = 1.
        else:
            key = 'localization' if self.try_map else 'slam'
            t = self.pending.get(key)
        if not t:
            return
        ns = stamp_id(t.header.stamp)
        if ns not in self.poses or not self.fresh(ns):
            return
        try:
            mb = matrix(t.transform.translation,t.transform.rotation) @ self.poses[ns]
        except ValueError:
            self.fail('Invalid correction')
            return
        if self.try_map:
            if not self.agrees_with_anchor(self.f_m @ mb):
                self.fallback('ICP disagrees with start')
                return
            fm = self.f_m
        else:
            fm = self.f_b @ np.linalg.inv(mb)
        anchor = TransformStamped()
        anchor.header.frame_id,anchor.child_frame_id = 'field','map'
        anchor.header.stamp = t.header.stamp
        v,q = anchor.transform.translation,anchor.transform.rotation
        v.x,v.y,v.z = fm[:3,3].tolist()
        q.x,q.y,q.z,q.w = Rotation.from_matrix(fm[:3,:3]).as_quat().tolist()
        self.static.sendTransform([anchor,t] if key == 'odom' else anchor)
        self.remember(t, ns)
        self.source,self.sent = key,ns
        if key != 'odom':
            self.tx.sendTransform(t)
        self.report(key)


def main():
    rclpy.init()
    node = Selector()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt,rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
