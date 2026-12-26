"""TF helpers with explicit source/target frame semantics."""

from typing import Optional

import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.duration import Duration
from tf2_ros import Buffer, TransformException


def get_current_pose(
    tf_buffer: Buffer,
    map_frame: str = "map",
    base_frame: str = "base_link",
    timeout_seconds: float = 0.5,
) -> Optional[PoseStamped]:
    """Return the pose of ``base_frame`` expressed in ``map_frame``.

    ``lookup_transform(map_frame, base_frame)`` is intentionally explicit:
    TF returns ``T_map_base``, which is the transform needed to represent the
    robot pose in the map. Do not reverse these two frame names.
    """
    try:
        transform = tf_buffer.lookup_transform(
            target_frame=map_frame,
            source_frame=base_frame,
            time=rclpy.time.Time(),
            timeout=Duration(seconds=timeout_seconds),
        )
    except TransformException:
        return None

    pose = PoseStamped()
    pose.header = transform.header
    pose.pose.position.x = transform.transform.translation.x
    pose.pose.position.y = transform.transform.translation.y
    pose.pose.position.z = transform.transform.translation.z
    pose.pose.orientation = transform.transform.rotation
    return pose
