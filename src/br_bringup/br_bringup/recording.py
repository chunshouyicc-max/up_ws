"""One rosbag per run, separate from the PGO save directory."""

from pathlib import Path
from datetime import datetime
import os
import shutil

TOPICS = [
    "/livox/lidar",
    "/livox/imu",
    "/fastlio2/lio_odom",
    "/tf",
    "/tf_static",
    "/pgo/loop_markers",
    "/br/mechanism/feedback",
    "/br/mechanism/status",
    "/br/mechanism/request_preview",
    "/br/mechanism/progress",
]


def command(root, site):
    parent = Path(root) / "bags" / site
    parent.mkdir(parents=True, exist_ok=True)
    if shutil.disk_usage(parent).free < 2 * 1024**3:
        raise RuntimeError("录包前可用空间不足 2 GiB")
    folder = parent / (datetime.now().strftime("%Y%m%d-%H%M%S") + f"-{os.getpid()}")
    print("ROS bag:", folder, flush=True)
    return ["ros2", "bag", "record", "-s", "mcap", "-o", str(folder), "--topics", *TOPICS]


if __name__ == "__main__":
    os.execvp("ros2", command(os.environ["UP_WS"], os.environ["BR_SITE"]))
