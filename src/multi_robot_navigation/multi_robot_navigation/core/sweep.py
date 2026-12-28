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


BODY_HALF = .35
PADDED_HALF = .40
EXIT_SPEED = .10


def separating(xy, vx, vy, wz):
    """Only pure translation strictly increasing distance from every margin hit."""
    if wz != 0. or not len(xy):
        return False
    nearby = xy[np.max(abs(xy), axis=1) <= PADDED_HALF]
    if not len(nearby):
        return False
    # Signed vector from closest point of the actual square to each obstacle.
    # Squared distance to this convex square is convex along a straight motion.
    normals = nearby - np.clip(nearby, -BODY_HALF, BODY_HALF)
    return bool(np.all(normals[:, 0]*vx + normals[:, 1]*vy < -1e-10))


def limit_exit(xy, cmd):
    vx, vy, wz = cmd
    speed = math.hypot(vx, vy)
    if speed > EXIT_SPEED and separating(xy, *cmd):
        ratio = EXIT_SPEED/speed
        return vx*ratio, vy*ratio, 0.
    return cmd


def blocked(xy,vx,vy,wz,horizon=.55):
    """Sample a 70 cm square with 5 cm margin along a constant body twist."""
    speed = math.hypot(vx,vy)
    if not len(xy) or (speed == 0 and wz == 0):
        return False
    if speed <= EXIT_SPEED+1e-9 and separating(xy, vx, vy, wz):
        # Only exempt those initially in the buffer, never other obstacles.
        xy = xy[np.max(abs(xy), axis=1) > PADDED_HALF]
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

    def check(self, xy, stamp, now, *, current=None, unsafe=False):
        if now-self.started >= 2.0:
            return 'lock'
        if stamp <= self.stamp:
            return 'wait'
        self.stamp = stamp
        if inside_body(xy if current is None else current):
            return 'lock'
        if unsafe or blocked(xy,*self.command):
            self.clear_count = 0
        else:
            self.clear_count += 1
        if self.clear_count >= 3:
            self.command = None
            return 'clear'
        return 'wait'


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


def approach_limit(xy, vx, vy, decel, latency=.15):
    """Soft braking envelope along a translation. The twist sweep still runs."""
    speed = math.hypot(vx, vy)
    if not len(xy) or speed < 1e-8:
        return math.inf
    # Ray/box slab intersection expressed in metres travelled along this direction.
    entry, exit_ = -math.inf, math.inf
    for coord, unit in zip(xy.T, (vx/speed, vy/speed)):
        if abs(unit) < 1e-8:
            exit_ = np.where(abs(coord) > PADDED_HALF, -math.inf, exit_)
        else:
            center = coord/unit
            half = PADDED_HALF/abs(unit)
            entry = np.maximum(entry, center-half)
            exit_ = np.minimum(exit_, center+half)
    ahead = entry[(entry > 0) & (entry <= exit_)]
    if not len(ahead):
        return math.inf
    b = decel*latency
    # Nonzero floor lets the directional guard arbitrate the last centimetres.
    return max(.06, math.sqrt(b*b+2*decel*float(ahead.min()))-b)
