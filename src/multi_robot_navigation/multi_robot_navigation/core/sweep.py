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
    x,y = xy.T
    for i in range(steps+1):
        t = i*horizon/steps
        a = wz*t
        s,c = math.sin(a),math.cos(a)
        u,v = (s/wz,(1-c)/wz) if abs(wz)>1e-7 else (t,0.)
        dx,dy = x-(u*vx-v*vy),y-(v*vx+u*vy)
        if np.any((abs(c*dx+s*dy) <= .40) & (abs(-s*dx+c*dy) <= .40)):
            return True
    return False
