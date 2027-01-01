"""Inspect local configuration only. Does not start ROS or write field data."""
import json
import math
import os
from pathlib import Path
from types import SimpleNamespace
import numpy as np
import yaml

from .areas import profile
from .geometry import pose
from .retry import preflight, ZONES
from .survey import operation_table, transform


def inspect(root, site, team, start, payload, max_error):
    rows = []

    def check(label, callback):
        try:
            rows.append(('OK',label,callback()))
        except (TypeError,KeyError,ValueError,IndexError,OSError,yaml.YAMLError) as exc:
            rows.append(('缺项',label,str(exc)))

    field=root/'field'
    robot=yaml.safe_load((field/'robot.yaml').read_text())
    starts=yaml.safe_load((field/'start_poses.yaml').read_text()) or {}
    for zone in ZONES:
        key=team+'_'+zone
        def reference():
            if key not in starts:
                raise ValueError('需实测支承面底盘中心和航向')
            t=pose(starts[key])
            expected=.6 if zone=='l1' else 0.
            if abs(t[2,3]-expected)>max_error:
                raise ValueError(f'高度与规则名义层面 {expected} m 不符，请复核场地基准')
            return '坐标格式及名义层高正常，仍需实测复位重复性'
        check(key,reference)

    def routes():
        g=json.loads((field/'topology_map.json').read_text())
        if not g['nodes'] or not g['edges']:
            raise ValueError('缺点或核验边，先用 ./run.sh points')
        for n in g['nodes'].values():
            transform(n)
        operation_table(g,robot.get('tools',{}))
        for e in g['edges']:
            cost=float(e.get('cost',1.))
            if (e.get('verified') is not True or e['from'] not in g['nodes'] or e['to'] not in g['nodes']
                    or not math.isfinite(cost) or cost<=0):
                raise ValueError('存在未确认或无效的路线')
        return f"{len(g['nodes'])} 个点，{len(g['edges'])} 条核验边"
    check('拓扑',routes)

    def alignment():
        from .geometry import digest
        folder=root/'maps'/site
        d=yaml.safe_load((folder/'alignment.yaml').read_text())
        pose(d['field_from_map'])
        if d['map_sha256']!=digest(folder/'map.pcd'):
            raise ValueError('地图变更，需重新标定')
        a,b=float(d['fit_max_m']),float(d['check_max_m'])
        if not (0<=a<=max_error and 0<=b<=max_error):
            raise ValueError(f'拟合或独立检查超限 {max_error} m')
        return f'拟合 / 独立检查最大残差 {a*1000:.1f} / {b*1000:.1f} mm'
    check('先验地图',alignment)

    def laser():
        m=pose(robot['base_from_lidar'])
        if np.allclose(m,pose([.35,0,.7,0,np.pi/12,0])):
            raise ValueError('仍是示例值，激光测量原点在前上边界，核对整机收拢尺寸')
        if np.allclose(m,pose([.160187,.000784,.625957,0,np.pi/12,0])):
            return 'BR3.0 左前、右后轮轴基准外参，需在行驶高度复核雷达原点离地高度和地平面'
        return '格式正确，仍需平面和现场独立复测'
    check('雷达外参',laser)

    def camera():
        if robot.get('base_from_depth_optical') is None:
            raise ValueError('尚未标定，当前不能融合相机点云')
        pose(robot['base_from_depth_optical'])
        return '已填固定外参，核对实际 frame_id、时间戳、机构是否运动'
    check('相机外参',camera)
    for load in ('empty','earth','sky'):
        def envelope():
            v=np.asarray(robot['footprints'][load],float)
            if v.shape!=(4,) or not np.isfinite(v).all() or min(v)<=0:
                raise ValueError('需实测含载荷和爪的前后左右距离')
            if load=='empty' and np.allclose(v,.35):
                return '仍等于 700 mm 示例包络，复核回区余量和旋转扫掠'
            return str(v.tolist())+' m'
        check('外廓 '+load,envelope)

    def levels():
        region=profile(root,site,team,payload)
        if not region:
            raise ValueError('仅核验边可预览，局部绕行未开放')
        return ', '.join(region['levels'])
    check('实测边界',levels)
    for mode in ('auto','odom'):
        def launchable():
            args=SimpleNamespace(start=start,return_to=start,site=site,team=team,mode=mode,
                                 fixture=True,l1_qualified=True,max_error=max_error)
            preflight(root,args)
            return '通过最小文件检查，需核实工装、L1 资格及设备'
        check('同区演练 '+mode, launchable)
    return rows


def main():
    print('仅读取本机配置。未启动 ROS、传感器或驱动。通过文件检查不代表可以动车。')
    result=inspect(Path(os.environ['UP_WS']),os.environ['BR_SITE'],os.environ['BR_TEAM'],
                   os.environ['BR_START'],os.environ['BR_PAYLOAD'],float(os.environ['BR_MAX_ERROR']))
    for state,label,detail in result:
        print(f'[{state}] {label}  {detail}')
    if any(state!='OK' for state,_,_ in result):
        raise SystemExit(2)


if __name__=='__main__':
    main()
