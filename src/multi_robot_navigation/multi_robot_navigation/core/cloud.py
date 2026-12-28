"""Navigation-only MID-360 / optical XYZ processing. SI units in base_link."""
import math

import numpy as np


def xyz_array(msg):
    """Organized and packed float32 XYZ. Preserve row padding, offsets and byte order."""
    points = {f.name:f for f in msg.fields}
    if not msg.width or not msg.height or msg.width*msg.height > 3000000:
        raise ValueError('empty or oversized cloud')
    if msg.row_step < msg.width*msg.point_step or len(msg.data) < msg.height*msg.row_step:
        raise ValueError('truncated cloud')
    fields = []
    for key in 'xyz':
        f = points.get(key)
        if f is None or f.datatype != 7 or f.count != 1 or f.offset+4 > msg.point_step:
            raise ValueError('expected float32 XYZ')
        fields.append(np.ndarray((msg.height,msg.width), buffer=msg.data,
                                 dtype='>f4' if msg.is_bigendian else '<f4', offset=f.offset,
                                 strides=(msg.row_step,msg.point_step)))
    return np.stack(fields,axis=-1).reshape(-1,3)


def self_masks(boxes):
    validated = []
    for box in boxes:
        b = np.array(box,dtype=float)
        if (b.shape != (6,) or not np.isfinite(b).all() or (b[3:]<=b[:3]).any()
                or b[2] < .04 or np.max(abs(b))>2):
            raise ValueError('自身遮罩需为实测 XYZ 最小/最大值，离地至少 4 cm')
        validated.append(b)
    return validated


def clean(xyz, base_from_sensor, optical=False, masks=()):
    a = np.asarray(xyz).reshape(-1,3)
    good = np.isfinite(a).all(axis=1)
    if optical:
        good &= (a[:,2] >= .15) & (a[:,2] <= 4.)
    a = a[good]
    if not len(a):
        raise ValueError('no finite returns')
    b = a @ base_from_sensor[:3,:3].T + base_from_sensor[:3,3]
    x,y,z = b.T
    # Retain the same 1 cm boundary band as the original hard stop.
    mask = ((np.maximum(abs(x),abs(y)) >= .34) & (x*x+y*y < 4.5**2)
            & (z > -1.5) & (z < 2.))
    for box in masks:
        mask &= ~((b >= box[:3]) & (b <= box[3:])).all(axis=1)
    return b[mask]


def columns(points, size):
    """Retain an actual XYZ sample per XY column of a single semantic class."""
    if not len(points):
        return points
    # clean() has clipped radius to 4.5 m. Direct lookup avoids sorting a
    # 300k-point depth image and never mixes floor, drops and solid objects.
    half = math.ceil(4.5/size)+1
    rc = np.floor(points[:,:2]/size).astype(np.int32)+half
    keys = rc[:,0]*(2*half) + rc[:,1]
    slots = np.full((2*half)**2,-1,dtype=np.int32)
    slots[keys] = np.arange(len(points),dtype=np.int32)
    return points[slots[slots>=0]]


def floor_plane(points):
    """Fit only near the expected support plane, with area and residual checks."""
    x,y,z = points.T
    keep = (abs(z) < .075) & (x*x+y*y < 9.)
    seeds = points[keep]
    if len(seeds) < 45:
        return None
    # Equal weight per XY cell, prefer a ground-like height over tops of objects.
    keys = np.floor(seeds[:,0]*10)*1000 + np.floor(seeds[:,1]*10)
    order = np.argsort(abs(seeds[:,2]))
    seeds = seeds[order[np.unique(keys[order],return_index=True)[1]]]
    if len(seeds) < 45:
        return None
    a = np.column_stack((seeds[:,:2],np.ones(len(seeds))))
    h = seeds[:,2]
    # Batch deterministic hypotheses. Never accept the top of a 5 cm fence as floor.
    triples = np.random.default_rng(731).integers(0,len(seeds),(48,3))
    triples = triples[abs(np.linalg.det(a[triples])) > .035]
    if not len(triples):
        return None
    planes = np.linalg.solve(a[triples], h[triples][...,None])[...,0]
    ok = (np.linalg.norm(planes[:,:2],axis=1) <= .045) & (abs(planes[:,2]) <= .025)
    if not ok.any():
        return None
    residual = abs(np.einsum('ij,kj->ik', a, planes[ok])-h[:,None])
    inliers = residual[:,np.argmax((residual<.012).sum(axis=0))] < .012
    for _ in range(2):
        if inliers.sum() < max(45,.55*len(seeds)):
            return None
        fit = np.linalg.lstsq(a[inliers],h[inliers],rcond=None)[0]
        inliers = abs(a @ fit-h)<.012
    if (inliers.sum() < max(45,.55*len(seeds)) or abs(fit[2])>.025 or
            np.linalg.norm(fit[:2])>.045 or
            np.linalg.eigvalsh(np.cov(seeds[inliers,:2],rowvar=False))[0] < .025):
        return None
    return fit


def classify(lidar, depth=None):
    """Return XYZI with labels 0 floor, 1 solid and 2 observed lower surface."""
    plane = floor_plane(lidar)
    a,b,c = plane if plane is not None else (0.,0.,0.)
    points = lidar if depth is None else np.concatenate((lidar,depth))
    if not len(points):
        raise ValueError('empty after range and self filtering')
    x,y,z = points.T
    h = (z-a*x-b*y-c)/math.sqrt(1+a*a+b*b)
    # Avoid replacing sparse positive returns with an invented free cell.
    solid = (h >= .03) & (h <= 1.5)
    lower = h < -.07
    support = (abs(h) <= .018) & (plane is not None)
    near = np.maximum(abs(x),abs(y)) < .70
    # Classify before sampling so a lower return cannot erase a fence hit.
    mask = (solid | lower) & near
    immediate = np.column_stack((points[mask],np.where(lower[mask],2.,1.)))
    layers = [immediate]
    for label, select, size in ((1, solid & ~near, .02), (2, lower & ~near, .02),
                                (0, support, .05)):
        layer = columns(points[select],size)
        layers.append(np.column_stack((layer,np.full(len(layer),label))))
    result = np.vstack(layers)
    if not len(result):
        raise ValueError('no classified returns')
    return result.astype(np.float32), plane
