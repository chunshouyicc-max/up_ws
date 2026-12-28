"""Field-aligned rolling costmap. Unknown support cannot authorize a new path."""
import math
import numpy as np
from scipy import ndimage
from scipy.sparse import csr_matrix
from scipy.sparse.csgraph import dijkstra
from scipy.spatial import cKDTree

from .motion import _rotation


class MovingReturns:
    """Conservative short-term occupancy forecast, no robot/team identification."""
    def __init__(self):
        self.stamp = self.odom = None
        self.centres = np.empty((0,2))
        self.velocity = np.empty((0,2))
        self.future = np.empty((0,2))

    def update(self, xy, odom, stamp):
        if stamp == self.stamp:
            return
        dt = (stamp-self.stamp)*1e-9 if self.stamp is not None else 0.
        if self.odom is not None:
            if (math.dist(self.odom[:2],odom[:2])>.5 or
                    abs(math.remainder(self.odom[2]-odom[2],math.tau))>math.radians(20)):
                dt = 0.
        self.odom = odom
        self.stamp = stamp
        # Snap in odom before clustering: turning the robot must not rotate cell
        # boundaries with it and create motion in returns from a fixed object.
        origin = np.rint(np.asarray(odom[:2])*10).astype(int)
        cells = np.rint((xy @ _rotation(odom[2]).T + odom[:2])*10).astype(int)-origin
        cells = cells[(abs(cells)<48).all(axis=1)]
        mask = np.zeros((97,97),bool)
        mask[tuple((cells+48).T)] = True
        cells = np.argwhere(mask)-48
        labels,_ = ndimage.label(mask,structure=np.ones((3,3)))
        ids = labels[tuple((cells+48).T)]
        groups = []
        for label in np.flatnonzero(np.bincount(ids) >= 3):
            pts = cells[ids==label]*.10
            if np.ptp(pts,axis=0).max() <= 1.3:
                groups.append(pts + origin*.10)
        centres = np.array([p.mean(axis=0) for p in groups]).reshape(-1,2)
        velocity = np.zeros_like(centres)
        forecast = []
        if len(centres) and len(self.centres) and .025 <= dt <= .25:
            distances, match = cKDTree(self.centres).query(centres)
            reverse = cKDTree(centres).query(self.centres)[1]
            for i,j in enumerate(match):
                if reverse[j] != i or not .12*dt < distances[i] <= 3.*dt:
                    continue
                v = (centres[i]-self.centres[j])/dt
                velocity[i] = v
                # Require two consistent displacements; keep unmatched hits in raw map.
                if np.dot(v,self.velocity[j]) > .04 and np.linalg.norm(v-self.velocity[j]) < 1.:
                    velocity[i] = .5*(v+self.velocity[j])
                    forecast.extend(groups[i]+t*velocity[i] for t in np.arange(.1,.61,.1))
        self.centres, self.velocity = centres, velocity
        self.future = np.vstack(forecast) if forecast else np.empty((0,2))

    def query(self, odom, now):
        if self.stamp is None or not 0 <= now-self.stamp < 250000000:
            return np.empty((0,2))
        return (self.future-odom[:2]) @ _rotation(odom[2])


class RollingGrid:
    resolution = .05
    half = 64
    size = 2*half+1

    def __init__(self, arena, pose, xy, support):
        x,y,z,yaw = pose
        self.pose = pose
        self.origin = (np.rint(np.array((x,y))/self.resolution)-self.half)*self.resolution
        self.level = arena.level(z)
        self.foot = arena.foot
        self.n = self.size
        v = np.arange(self.n)*self.resolution
        xx,yy = np.meshgrid(v+self.origin[0],v+self.origin[1])
        inside = self.level.allows(xx,yy)
        points = xy @ _rotation(yaw).T + pose[:2]
        self.hits = self._mask(points)
        ground = self._mask(support @ _rotation(yaw).T + pose[:2])
        # Only interpolate small gaps between observed ground samples. Include
        # the ground currently supporting the robot, not an arbitrary free disk.
        seen = (ndimage.distance_transform_edt(~ground)*self.resolution <= .16
                if ground.any() else ground.copy())
        seen |= (xx-x)**2+(yy-y)**2 <= .35**2
        # Erode observed support and boundaries; circumscribed radius covers any yaw.
        # The grid boundary is unknown too, especially for extended payloads.
        walkable = np.pad(inside & ~self.hits & seen,1,constant_values=False)
        clearance = ndimage.distance_transform_edt(walkable)[1:-1,1:-1]*self.resolution
        safe = self.foot.radius + .05 + math.sqrt(2)*self.resolution
        self.free = clearance > safe
        # During execution use the measured pose (not a second snapped centre).
        # Retain half a diagonal of raster uncertainty in addition to 5 cm.
        self.tracked = clearance > self.foot.radius+.05+self.resolution/math.sqrt(2)
        self.cost = 1. + 3.*np.exp(-5.*np.maximum(0,clearance-safe))
        self.display = np.where(self.free, np.rint(22*(self.cost-1)), 100).astype(np.int8)
        self.display[inside & ~seen & ~self.hits] = -1
        # For a commissioned edge use the actual oriented footprint, not the
        # detour circle, so an aligned chassis can still traverse a narrow lane.
        cx,cy,rx,ry = self.foot.box(0,0,yaw)
        self.direct = self.level.allows(xx+cx,yy+cy,rx,ry)
        if len(points):
            # Test occupancy by dilating hits in body axes, with a cell allowance.
            radius = math.ceil((self.foot.radius+.08)/self.resolution)
            k = np.arange(-radius,radius+1)*self.resolution
            dx,dy = np.meshgrid(k,k)
            c,s = math.cos(yaw),math.sin(yaw)
            u,w = -c*dx-s*dy, s*dx-c*dy
            kernel = ((u >= -self.foot.rear-.05)&(u <= self.foot.front+.05)&
                      (w >= -self.foot.right-.05)&(w <= self.foot.left+.05))
            self.direct &= ~ndimage.binary_dilation(self.hits,structure=kernel)

    def _mask(self, points):
        result = np.zeros((self.n,self.n),bool)
        cr = np.rint((points-self.origin)/self.resolution).astype(int)
        cr = cr[((cr >= 0)&(cr < self.n)).all(axis=1)]
        result[cr[:,1],cr[:,0]] = True
        return result

    def cell(self, point):
        return np.rint((np.array(point[:2])-self.origin)/self.resolution).astype(int)[::-1]

    def line(self, start, end, *, direct=False, tracking=False):
        a,b = self.cell(start),self.cell(end)
        if np.any(a<0) or np.any(a>=self.n) or np.any(b<0) or np.any(b>=self.n):
            return False
        r,c = np.rint(np.linspace(a,b,2*max(abs(b-a))+1)).astype(int).T
        mask = self.direct if direct else self.tracked if tracking else self.free
        if not mask[r,c].all():
            return False
        # Do not cut through diagonally touching obstacles.
        return bool(mask[r[1:],c[:-1]].all() and mask[r[:-1],c[1:]].all())

    def clipped(self, end):
        start = np.asarray(self.pose[:2])
        delta = np.asarray(end[:2])-start
        return start+delta*min(1.,2.40/max(.001,np.linalg.norm(delta)))

    def plan(self, target):
        """Shortest weighted 8-connected path, then visibility pruning."""
        start = self.pose[:2]
        a,b = self.cell(start),self.cell(target)
        if np.any(b<0) or np.any(b>=self.n) or not self.free[tuple(a)] or not self.free[tuple(b)]:
            return []
        if self.line(start,target):
            return [tuple(target[:2])]
        idx = np.arange(self.n*self.n).reshape(self.n,self.n)
        src,dst,weights = [],[],[]
        for dr,dc in ((0,1),(1,0),(1,1),(1,-1)):
            ok = self.free & np.roll(self.free,(-dr,-dc),axis=(0,1))
            if dr and dc:
                ok &= np.roll(self.free,-dr,axis=0) & np.roll(self.free,-dc,axis=1)
            if dr:
                ok[-1,:] = False
            if dc:
                ok[:, -1 if dc>0 else 0] = False
            i = idx[ok]
            j = i+dr*self.n+dc
            src.append(i)
            dst.append(j)
            weights.append(math.hypot(dr,dc)*.5*(self.cost.flat[i]+self.cost.flat[j]))
        graph = csr_matrix((np.concatenate(weights),(np.concatenate(src),np.concatenate(dst))),
                           shape=(idx.size,idx.size))
        first,last = idx[tuple(a)],idx[tuple(b)]
        costs,prev = dijkstra(graph,directed=False,indices=first,return_predecessors=True)
        if not np.isfinite(costs[last]):
            return []
        path = [tuple(target[:2])]
        while prev[last] != first:
            last = prev[last]
            path.append(tuple(self.origin + self.resolution*np.array([last%self.n,last//self.n])))
        path.append(tuple(start))
        out = []
        while len(path)>1:
            current = path.pop()
            k = next((i for i,p in enumerate(path) if self.line(current,p)),None)
            if k is None:
                return []
            out.append(path[k])
            path = path[:k+1]
        return out
