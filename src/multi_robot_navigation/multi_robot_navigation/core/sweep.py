"""Planar obstacle stop for the preview controller, using the IMU-frame cloud."""
import math
import numpy as np


def project(xyz, base_from_imu):
    pts = np.asarray(xyz, dtype=float)
    pts = pts[np.isfinite(pts).all(axis=1)]
    if not len(pts):
        raise ValueError('No finite points')
    pts = pts @ base_from_imu[:3,:3].T + base_from_imu[:3,3]
    x,y,z = pts.T
    # Exclude only the inner self box. Keep the boundary band for the sweep.
    use = ((z > .04) & (z < 1.2) & (np.maximum(abs(x),abs(y)) >= .34)
           & (x*x+y*y < 9.0))
    return pts[use,:2]


def blocked(xy,vx,vy,wz,horizon=.55):
    """Sample a 70 cm square with 5 cm margin along a constant body twist."""
    speed = math.hypot(vx,vy)
    if not len(xy) or (speed == 0 and wz == 0):
        return False
    steps = math.ceil((speed+.57*abs(wz))*horizon/.025)
    if steps>100:
        return True
    # Triangle inequality bounds the entire rotating square and its centre travel.
    x,y = xy.T
    reachable = x*x + y*y <= (math.sqrt(2)*.40 + speed*horizon + 1e-8)**2
    if not np.any(reachable):
        return False
    x,y = xy[reachable].T
    for i in range(steps+1):
        t = i*horizon/steps
        a = wz*t
        s,c = math.sin(a),math.cos(a)
        u,v = (s/wz,(1-c)/wz) if abs(wz)>1e-7 else (t,0.)
        dx,dy = x-(u*vx-v*vy),y-(v*vx+u*vy)
        if np.any((abs(c*dx+s*dy) <= .40) & (abs(-s*dx+c*dy) <= .40)):
            return True
    return False


class ObstacleWait:
    """Keep zero velocity until the original predicted motion is clear."""
    def __init__(self):
        self.command = None
        self.clear_count = 0

    def begin(self, command, stamp, now):
        self.command = command
        self.started = now
        self.stamp = stamp
        self.clear_count = 0

    def check(self, xy, stamp, now):
        if now-self.started >= 2.0:
            return 'lock'
        if stamp <= self.stamp:
            return 'wait'
        self.stamp = stamp
        if inside_body(xy):
            return 'lock'
        if blocked(xy,*self.command):
            self.clear_count = 0
        else:
            self.clear_count += 1
        if self.clear_count >= 3:
            self.command = None
            return 'clear'
        return 'wait'


BODY_HALF = .35


def body_mask(xy):
    return (abs(xy[:,0]) <= BODY_HALF) & (abs(xy[:,1]) <= BODY_HALF)


def inside_body(xy):
    return bool(np.any(body_mask(xy)))


def body_detail(xy):
    hits = xy[body_mask(xy)]
    if not len(hits):
        return '当前帧车身范围内无点'
    x,y = hits[np.argmin(np.sum(hits**2, axis=1))]
    side = ('前','左','后','右')[int(np.argmax([x,y,-x,-y]))]
    return (f'base_link 最近命中点靠{side}侧 x={x:+.3f} m y={y:+.3f} m '
            f'距中心={math.hypot(x,y):.3f} m 命中={len(hits)}点 '
            f'车身半长/半宽={BODY_HALF:.2f} m')
