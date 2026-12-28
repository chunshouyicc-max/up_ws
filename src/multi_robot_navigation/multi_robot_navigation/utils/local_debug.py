"""ROS visualization of the actual local planner inputs/decision."""
from array import array
import math
import numpy as np
from rclpy.time import Time
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py.point_cloud2 import create_cloud_xyz32
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid, Path
from std_msgs.msg import Header, String


class LocalDebug:
    def __init__(self,node):
        self.node = node
        self.future = node.create_publisher(PointCloud2,'/br/predicted_obstacles',1)
        self.grid = node.create_publisher(OccupancyGrid,'/br/local_costmap',1)
        self.plan = node.create_publisher(Path,'/br/local_plan',1)
        self.status = node.create_publisher(String,'/br/local_status',1)

    def forecast(self, xy, ns):
        if ns is None or not self.future.get_subscription_count():
            return
        header = Header(frame_id='base_link',stamp=Time(nanoseconds=ns).to_msg())
        xyz = np.column_stack((xy,np.zeros(len(xy)))).astype('f4')
        self.future.publish(create_cloud_xyz32(header,xyz))

    def publish(self,result):
        g = result.grid
        header = Header(frame_id='field',stamp=self.node.get_clock().now().to_msg())
        if self.grid.get_subscription_count():
            msg = OccupancyGrid(header=header)
            msg.info.resolution = g.resolution
            msg.info.width = msg.info.height = g.n
            p = msg.info.origin
            p.orientation.w = 1.
            p.position.x,p.position.y = map(float,g.origin-g.resolution/2)
            p.position.z = g.level.z
            msg.data = array('b',g.display.tobytes())
            self.grid.publish(msg)
        path = Path(header=header)
        if result.path:
            for xy in [g.pose,*result.path]:
                p = PoseStamped(header=header)
                p.pose.position.x,p.pose.position.y = float(xy[0]),float(xy[1])
                p.pose.position.z = g.level.z
                p.pose.orientation.z = math.sin(g.pose[3]/2)
                p.pose.orientation.w = math.cos(g.pose[3]/2)
                path.poses.append(p)
        self.plan.publish(path)
        self.status.publish(String(data=f'{g.level.name} {result.state} via={len(result.path)}'))
