"""Short-horizon planar estimates in continuous odom, independent of field alignment."""
import math
from collections import deque

import numpy as np

from .omni import rotate, wrap


class BodyVelocity:
    """Use the base centre, including its IMU lever arm. Stamps in nanoseconds."""
    def __init__(self):
        self.prev = self.value = None

    def update(self, stamp, pose):
        if self.prev is None:
            self.prev = stamp, pose
            return None
        old, (x, y, a) = self.prev
        if stamp == old:
            return self.value
        dt = (stamp-old)*1e-9
        dx, dy, da = pose[0]-x, pose[1]-y, wrap(pose[2]-a)
        self.prev = stamp, pose
        if not .005 <= dt <= .3 or math.hypot(dx, dy) > 4*dt or abs(da) > 5*dt:
            self.value = None
            return None
        vx, vy = rotate(dx/dt, dy/dt, -a-da/2)
        rate = (vx, vy, da/dt)
        if self.value is not None:
            old_xy = rotate(*self.value[:2], -da)
            k = dt/(.14+dt)
            rate = tuple(p+k*(v-p) for p, v in zip((*old_xy, self.value[2]), rate))
        self.value = rate
        return rate


def _rotation(yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([[c, -s], [s, c]])


class ScanHistory:
    """Keep actual hits in odom. Never decimate or replace the current hard guard."""
    def __init__(self, memory_s, *, cell=.03, limit=2048):
        if not 0 <= memory_s <= 1.:
            raise ValueError('memory_s must be in [0,1]')
        self.cell, self.limit = cell, limit
        self.ttl = int(memory_s*1e9)
        self.frames = deque(maxlen=10)
        self.last = None

    def add(self, stamp, xy, pose):
        if not self.ttl:
            return
        if self.last is not None:
            old, p = self.last
            if stamp == old:
                return
            if (stamp < old or stamp-old > self.ttl or math.dist(p[:2], pose[:2]) > .5
                    or abs(wrap(p[2]-pose[2])) > math.radians(20)):
                self.frames.clear()
        self.last = stamp, pose
        if len(xy):
            # One measured point per cell per frame. Bound memory by distance.
            cells = np.floor(xy/self.cell).astype(np.int32)
            keys = cells[:, 0]*512 + cells[:, 1]
            _, indices = np.unique(keys, return_index=True)
            hits = xy[indices]
            if len(hits) > self.limit:
                hits = hits[np.argpartition(np.sum(hits**2, axis=1), self.limit-1)[:self.limit]]
            self.frames.append((stamp, hits @ _rotation(pose[2]).T + pose[:2]))

    def query(self, now, pose):
        while self.frames and now-self.frames[0][0] >= self.ttl:
            self.frames.popleft()
        if self.last and now < self.last[0]:
            self.frames.clear()
            self.last = None
        if not self.frames:
            return np.empty((0, 2))
        return (np.concatenate([pts for _, pts in self.frames])-pose[:2]) @ _rotation(pose[2])


def reproject(xy, source, current):
    """Re-express the complete sensor frame at a later base pose in odom."""
    offset = np.asarray(source[:2])-current[:2]
    return xy @ _rotation(source[2]-current[2]).T + offset @ _rotation(current[2])
