"""Survey using independent checkpoints, with optional transfer of a field graph."""
import json
import math
import os
import tempfile
from pathlib import Path

import numpy as np
import yaml
from scipy.spatial.transform import Rotation

from .geometry import pose, digest, fit, xyzrpy


def write_safe(path, text, *, replace=False):
    """Replace only after a complete write. Preserve a version before edits."""
    path = Path(path)
    if path.is_symlink():
        raise ValueError('拒绝写入符号链接')
    path.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.NamedTemporaryFile('w', dir=path.parent, delete=False) as out:
        out.write(text)
        out.flush()
        os.fsync(out.fileno())
    tmp = Path(out.name)
    try:
        if replace:
            if path.exists():
                os.link(path, path.with_name(path.name+'.bak-'+tmp.name))
            os.replace(tmp, path)
        else:
            os.link(tmp, path)
    finally:
        tmp.unlink(missing_ok=True)


def node(t):
    q = Rotation.from_matrix(t[:3,:3]).as_quat()
    return dict(position=dict(zip('xyz',t[:3,3].tolist())),
                orientation=dict(zip('xyzw',q.tolist())))


def transform(n):
    p, q = n['position'], n['orientation']
    t = np.eye(4)
    t[:3,3] = [p[k] for k in 'xyz']
    xyzw = np.array([q[k] for k in 'xyzw'], dtype=float)
    if not np.isfinite(t).all() or not math.isclose(np.linalg.norm(xyzw), 1., abs_tol=.001):
        raise ValueError('目标位姿无效')
    t[:3,:3] = Rotation.from_quat(xyzw).as_matrix()
    return t


def observed(folder):
    path = folder/'waypoints.yaml'
    if not path.exists():
        return {}
    data = yaml.safe_load(path.read_text())
    if data['frame'] != 'map':
        raise ValueError('需要 map 系打点')
    return {str(k):np.asarray(v['map_from_base'],dtype=float) for k,v in data['points'].items()}


def solve(rows, limit):
    # A third independent physical landmark must actually test the chosen baseline.
    if not math.isfinite(limit) or limit <= 0:
        raise ValueError('误差限应大于零')
    t, train, check = fit(rows)
    for prefix in ('m','f'):
        xy = np.array([[float(r[prefix+a]) for a in 'xy'] for r in rows])
        chosen = xy[[r['role']=='fit' for r in rows]]
        tests = xy[[r['role']=='check' for r in rows]]
        if min(np.linalg.norm(a-b) for a in tests for b in chosen) < .05:
            raise ValueError('检查点与拟合点重合或距离不足 5 cm')
        if max(np.linalg.norm(a-b) for a in chosen for b in chosen) < 1.0:
            raise ValueError('参考点基线短于 1 m，请选更远的特征')
    if max(train,check) > limit:
        raise ValueError(f'标定拒绝，拟合 {train:.4f} m，检查 {check:.4f} m')
    return t, train, check


def anchored(mb, fb, m_check, f_check, limit):
    """One measured base pose supplies yaw; a distant point checks the result."""
    if not np.isfinite(limit) or limit <= 0:
        raise ValueError('误差限无效')
    for m in (mb, fb):
        if m.shape != (4,4) or not np.isfinite(m).all() or abs(m[2,2]-1.) > .004:
            raise ValueError('单姿态法要求在水平面停车')
    fm = pose([0.,0.,0.,0.,0.,xyzrpy(fb)[5]-xyzrpy(mb)[5]])
    fm[:3,3] = fb[:3,3]-fm[:3,:3]@mb[:3,3]
    if np.linalg.norm(fb[:2,3]-np.array(f_check[:2])) < 1.:
        raise ValueError('请选至少 1 m 之外的独立检查点')
    err = float(np.linalg.norm((fm@np.r_[m_check,1.])[:3]-f_check))
    if not math.isfinite(err) or err > limit:
        raise ValueError(f'独立检查误差 {err:.4f} m，拒绝使用')
    return fm,err


def tower_targets(towers, distance, yaw):
    """Apply one measured approach and reflect it across the two field axes."""
    if not math.isfinite(distance) or distance <= 0 or not math.isfinite(yaw):
        raise ValueError('请输入正的距离和有效角度')
    targets = {}
    for key, centre in towers.items():
        x,y,z = centre
        dx = math.cos(yaw) * (1 if x<0 else -1)
        dy = math.sin(yaw) * (1 if y>0 else -1)
        targets['L2_'+key+'_work'] = [x-distance*dx, y-distance*dy,z,0.,0.,math.atan2(dy,dx)]
    return targets


def generate(folder, catalog, graph):
    """Keep measured, templated and conflicting targets auditable."""
    data = yaml.safe_load((folder/'alignment.yaml').read_text())
    if data['map_sha256'] != digest(folder/'map.pcd'):
        raise ValueError('地图不匹配，禁止套用标定')
    fm = pose(data['field_from_map'])
    mf = np.linalg.inv(fm)
    candidates = {}
    def put(name, fb, source):
        if name in candidates:
            raise ValueError('名称冲突，请先改名 '+name)
        candidates[name] = dict(source=source,field=node(fb),map=node(mf@fb))
    for name,n in graph['nodes'].items():
        put(name,transform(n),'graph')
    for name,values in catalog['targets'].items():
        if name in candidates:
            if graph['nodes'][name].get('recorded_base'):
                continue
            if not np.allclose(transform(candidates[name]['field']),pose(values)):
                raise ValueError('已导入的同名节点与模板冲突 '+name)
            continue
        put(name,pose(values),'template')
    for name,mb in observed(folder).items():
        if name in candidates:
            candidates[name]['measured_field'] = node(fm@mb)
        else:
            put(name,fm@mb,'recorded')
    if not candidates:
        raise ValueError('还没有可换算的操作目标')
    result = dict(map_sha256=data['map_sha256'],targets=candidates)
    write_safe(folder/'candidates.json',json.dumps(result,indent=2,ensure_ascii=False,allow_nan=False),replace=True)
    return candidates


def operation_node(tools, tool, target, approach):
    """Field target XY, support Z and approach angle from base towards work."""
    sign = {'sky': 1, 'earth': -1}[tool]
    params = tools[tool]
    d, b = float(params['distance_m']), float(params['lateral_m'])
    x, y, z = target
    if d <= 0 or not np.isfinite([d, b, x, y, z, approach]).all():
        raise ValueError('请检查夹爪距离、目标坐标和接近方向')
    yaw = approach if sign == 1 else approach + math.pi
    a = sign * d
    c, s = math.cos(yaw), math.sin(yaw)
    result = node(pose([x-c*a+s*b, y-s*a-c*b, z, 0., 0., yaw]))
    result['operation'] = dict(tool=tool, target=list(target), approach=approach,
                               offset=[a, b])
    return result


def operation_table(graph, tools, only=None):
    """Path carries poses only. Require an unambiguous planar pose per tool."""
    poses = {}
    for name, item in graph['nodes'].items():
        t = transform(item)
        poses[name] = [*t[:3, 3], math.atan2(t[1, 0], t[0, 0])]
    table = []
    for name, item in graph['nodes'].items():
        if 'operation' not in item or (only is not None and name != only):
            continue
        op = item['operation']
        expected = operation_node(tools, op['tool'], op['target'], op['approach'])
        if (not np.allclose(transform(expected), transform(item), atol=1e-8, rtol=0)
                or op['offset'] != expected['operation']['offset']):
            raise ValueError(f'{name} 夹爪参数或停车位已变化，请重新生成并核验连边')
        for other, p in poses.items():
            if (other != name and math.dist(p[:3], poses[name][:3]) < 1e-6
                    and abs(math.remainder(p[3]-poses[name][3], math.tau)) < 1e-6):
                raise ValueError(f'{name} 和 {other} 停车位重合，无法区分操作')
        table.append(dict(goal=poses[name], **op))
    return table
