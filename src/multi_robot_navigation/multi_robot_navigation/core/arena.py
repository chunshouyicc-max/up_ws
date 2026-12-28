"""Same-floor permissions. Site surveys can only shrink the nominal domain."""
from dataclasses import dataclass
import math
import numpy as np


def rect(box):
    try:
        x0,y0,x1,y1 = map(float,box)
    except (TypeError,ValueError) as exc:
        raise ValueError(f'请填写 [xmin,ymin,xmax,ymax] 的四个实测值，收到 {box}') from exc
    if not all(map(math.isfinite,(x0,y0,x1,y1))) or x0 >= x1 or y0 >= y1:
        raise ValueError(f'非法区域 {box}')
    return x0,y0,x1,y1


def contains(box, x, y, dx=0., dy=0.):
    a,b,c,d = box
    return (x-dx >= a-1e-9) & (y-dy >= b-1e-9) & (x+dx <= c+1e-9) & (y+dy <= d+1e-9)


def overlaps(box, x, y, dx, dy):
    a,b,c,d = box
    return (x+dx >= a) & (y+dy >= b) & (x-dx <= c) & (y-dy <= d)


@dataclass(frozen=True)
class Footprint:
    front: float
    rear: float
    left: float
    right: float

    def __post_init__(self):
        if not all(.35 <= v <= 2 for v in (self.front,self.rear,self.left,self.right)):
            raise ValueError('外廓必须包含 0.70 m 底盘，按前后左右各填 0.35~2 m')

    @property
    def radius(self):
        return math.hypot(max(self.front,self.rear),max(self.left,self.right))

    def box(self,x,y,yaw):
        c,s = math.cos(yaw), math.sin(yaw)
        a,b = (self.front-self.rear)*.5, (self.left-self.right)*.5
        w,h = (self.front+self.rear)*.5, (self.left+self.right)*.5
        return x+a*c-b*s, y+a*s+b*c, abs(c)*w+abs(s)*h, abs(s)*w+abs(c)*h

    def hit(self, xy):
        if not len(xy):
            return False
        x,y = xy.T
        return bool(np.any((x<=self.front)&(x>=-self.rear)&(y<=self.left)&(y>=-self.right)))


class Level:
    def __init__(self, key, spec, survey, team):
        self.name, self.z = key, float(spec['z'])
        self.bounds = rect(spec['bounds'])
        self.site = rect(survey['bounds'])
        self.extra = [rect(b) for b in survey.get('exclude', [])]
        self.banned = [rect(b) for b in spec['forbidden']] + self.extra
        self.transfer = rect(spec['transfer_'+team]) if key == 'l1' else None
        self.team = team
        self.edge = .05 if key == 'l2' else 0.
        if not math.isfinite(self.z):
            raise ValueError('非法层高')

    def allows(self, x, y, dx=0., dy=0.):
        # Same routine for an entire raster and individual full-footprint queries.
        dx,dy = dx+self.edge,dy+self.edge
        ok = contains(self.bounds,x,y,dx,dy)
        if self.transfer:
            a,b,c,d = self.transfer
            joined = (min(a,self.bounds[0]), b, max(c,self.bounds[2]), d)
            ok = ok | contains(joined,x,y,dx,dy)
        ok = ok & contains(self.site,x,y,dx,dy)
        if self.name != 'l2':
            ok = ok & (x+dx <= -.015 if self.team=='red' else x-dx >= .015)
        for box in self.banned:
            ok = ok & ~np.asarray(overlaps(box,x,y,dx,dy))
        return ok


class Arena:
    def __init__(self, config):
        team = config['team']
        if team not in ('red','blue'):
            raise ValueError('未知队色')
        self.foot = Footprint(*config['footprint'])
        if not isinstance(config['levels'],dict) or set(config['levels'])-{'ground','l1','l2'}:
            raise ValueError('levels 只接受 ground、l1 和 l2')
        self.levels = [Level(k, config['model'][k], v, team)
                       for k,v in config['levels'].items()]
        if not self.levels:
            raise ValueError('至少需要一个已测楼层')

    def level(self, z):
        matches = [level for level in self.levels if abs(level.z-z) <= .12]
        if len(matches) != 1:
            raise ValueError(f'未核验楼层 z={z:.3f}')
        return matches[0]

    def valid(self, pose):
        x,y,z,yaw = pose
        return bool(self.level(z).allows(*self.foot.box(x,y,yaw)))

    def sweep(self, pose, cmd, xy, horizon=.55):
        """Conservative field AABB plus oriented load against current obstacle points."""
        x,y,z,yaw = pose
        vx,vy,w = cmd
        level = self.level(z)
        steps = max(1,math.ceil((math.hypot(vx,vy)+self.foot.radius*abs(w))*horizon/.02))
        c,s = math.cos(yaw),math.sin(yaw)
        # Keep per-control-tick cost independent of far-field cloud density.
        if len(xy):
            reach = self.foot.radius + math.hypot(vx,vy)*horizon
            xy = xy[np.einsum('ij,ij->i',xy,xy) <= (reach+1e-6)**2]
        for t in np.linspace(0,horizon,steps+1):
            a = w*t
            ca,sa = math.cos(a),math.sin(a)
            u,v = (sa/w,(1-ca)/w) if abs(w)>1e-7 else (t,0.)
            dx,dy = u*vx-v*vy, v*vx+u*vy
            if not level.allows(*self.foot.box(x+c*dx-s*dy,y+s*dx+c*dy,yaw+a)):
                return 'FIELD_BOUNDARY'
            if len(xy):
                # Includes protrusions in addition to P0's bare chassis.
                xx,yy = xy[:,0]-dx,xy[:,1]-dy
                if self.foot.hit(np.column_stack((ca*xx+sa*yy, -sa*xx+ca*yy))):
                    return 'FOOTPRINT'
        return ''
