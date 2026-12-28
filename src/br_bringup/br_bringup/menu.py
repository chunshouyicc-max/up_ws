"""Interactive BR workflow. Only the live point and goal actions need ROS."""
import csv
import io
import json
import math
import os
import subprocess
import sys
from pathlib import Path

import numpy as np
import yaml

from .geometry import digest, pose, xyzrpy
from .survey import operation_node, operation_table
from .survey import anchored, generate, observed, solve, tower_targets, transform, write_safe


def choose(prompt, values):
    items = list(values)
    if not items:
        raise ValueError('没有可选项')
    for i,value in enumerate(items,1):
        print(f' {i}. {value}')
    k = int(input(prompt+' > '))
    if not 1 <= k <= len(items):
        raise ValueError('选项超出范围')
    return items[k-1]


def numbers(prompt,n):
    v = [float(x) for x in input(prompt+' > ').replace(',',' ').split()]
    if len(v)!=n or not np.isfinite(v).all():
        raise ValueError(f'需要 {n} 个有限数字')
    return v


def live(action, name=''):
    import rclpy
    from interface.srv import Waypoint
    rclpy.init()
    n = rclpy.create_node('br_point_menu')
    try:
        client = n.create_client(Waypoint,'/pgo/waypoint')
        if not client.wait_for_service(timeout_sec=3):
            raise ValueError('请先在另一终端启动建图')
        future = client.call_async(Waypoint.Request(action=action,name=name))
        rclpy.spin_until_future_complete(n,future,timeout_sec=4)
        if not future.done():
            raise ValueError('未收到确认，请查询列表后再操作')
        result = future.result()
        if not result.success:
            raise ValueError(result.message)
        print('已确认，当前点位',list(result.names))
        return list(result.names)
    finally:
        n.destroy_node()
        rclpy.try_shutdown()


def survey(folder, catalog, graph, starts, limit):
    if not (folder/'map.pcd').is_file():
        raise ValueError('请先保存地图')
    signature = digest(folder/'map.pcd')
    rows = []
    free = dict(catalog['references'])
    # A measured base position can only be paired with the same base reference.
    bases = {name:transform(n)[:3,3].tolist() for name,n in graph['nodes'].items()}
    for name,values in {**catalog['targets'],**starts}.items():
        position = list(values[:3])
        if name in bases and not np.allclose(bases[name],position):
            raise ValueError('重复目标定义不一致 '+name)
        bases[name] = position
    marks = observed(folder)
    known = {f'停车位 {name}': name for name in bases if name in marks}
    while len(rows)<3 or input('再加一个检查点？[y/N] ').lower()=='y':
        role = 'fit' if len(rows)<2 else 'check'
        key = choose('选择'+('拟合点' if role=='fit' else '独立检查点'),[*known,*free,'自定义基准'])
        if key in known:
            name = known.pop(key)
            m = marks[name][:3,3].tolist()
            f = bases[name]
            print('回环修正后的 map 底盘坐标',m,'对应 field', f)
        else:
            f = numbers('已知 field X Y Z（米）',3) if key=='自定义基准' else free.pop(key)
            print('对应 field 坐标',f)
            m = numbers('同一物理特征在 map 点云中的 X Y Z（米）',3)
        rows.append(dict(zip('role mx my mz fx fy fz'.split(),[role,*m,*f])))
    t,train,check = solve(rows,limit)
    print('field_from_map [m,rad]',xyzrpy(t),'拟合最大误差',train,'检查最大误差',check)
    if input('输入 SAVE 确认标定 > ')!='SAVE':
        return
    if signature != digest(folder/'map.pcd'):
        raise ValueError('标定过程中地图已更换')
    data = dict(map_sha256=signature,field_from_map=xyzrpy(t),fit_max_m=train,check_max_m=check,points=rows)
    write_safe(folder/'alignment.yaml',yaml.safe_dump(data),replace=True)
    out = io.StringIO()
    w = csv.DictWriter(out,fieldnames=list(rows[0]))
    w.writeheader()
    w.writerows(rows)
    write_safe(folder/'points.csv',out.getvalue(),replace=True)
    if marks or graph['nodes'] or catalog['targets']:
        result = generate(folder,catalog,graph)
        print('已推算',len(result),'个目标，结果见',folder/'candidates.json')


def single_pose(folder,catalog,graph,starts,limit):
    sig=digest(folder/'map.pcd')
    marks=observed(folder)
    known={name:transform(n) for name,n in graph['nodes'].items()}
    for name,values in {**catalog['targets'],**starts}.items():
        if name in known and not np.allclose(known[name],pose(values)):
            raise ValueError('同名位姿不一致 '+name)
        known[name]=pose(values)
    name=choose('选择精确对齐过方向的实测停车点',[k for k in marks if k in known])
    ref=choose('选择独立检查点',catalog['references'])
    mc=numbers('检查点 map X Y Z（米）',3)
    fc=catalog['references'][ref]
    fm,err=anchored(marks[name],known[name],mc,fc,limit)
    print('field_from_map',xyzrpy(fm),'独立检查误差',err)
    if input('确认朝向有物理基准，输入 SAVE > ')!='SAVE':
        return
    if digest(folder/'map.pcd')!=sig:
        raise ValueError('地图已更换')
    data=dict(field_from_map=xyzrpy(fm), map_sha256=sig, anchor=name,
              check_max_m=err, check_ref=ref, check_map=mc, check_field=fc)
    write_safe(folder/'alignment.yaml',yaml.safe_dump(data,allow_unicode=True),replace=True)
    print('已生成候选',len(generate(folder,catalog,graph)))


def save_graph(path,graph):
    write_safe(path,json.dumps(graph,indent=2,ensure_ascii=False,allow_nan=False),replace=True)


def wait_ready():
    import time
    import rclpy
    from std_msgs.msg import Bool
    rclpy.init()
    n=rclpy.create_node('br_readiness')
    ready={}
    try:
        for part in ('controller','planner'):
            n.create_subscription(Bool, '/br/'+part+'_ready',
                lambda m,key=part:ready.update({key:time.monotonic() if m.data else 0.}),1)
        end=time.monotonic()+6
        while time.monotonic()<end:
            rclpy.spin_once(n,timeout_sec=.1)
            if len(ready)==2 and time.monotonic()-min(ready.values())<.35:
                return
        raise SystemExit('调度或控制未收到新鲜位姿/点云，未发目标')
    finally:
        n.destroy_node()
        rclpy.try_shutdown()


def main():
    root = Path(os.environ['UP_WS'])
    folder = root/'maps'/os.environ['BR_SITE']
    cfg = root/'field'
    topo = cfg/'topology_map.json'
    start = os.environ['BR_TEAM']+'_'+os.environ['BR_START']
    limit = float(os.environ['BR_MAX_ERROR'])
    print('当前地图',folder,'启动位',start)
    if sys.argv[1:]==['goal']:
        graph = json.loads(topo.read_text())
        target = choose('选择已核验的目标',['取消导航',*graph['nodes']])
        if target!='取消导航':
            wait_ready()
        topic = '/nav_cancel' if target=='取消导航' else '/nav_goal_name'
        subprocess.run(['ros2','topic','pub','--once','--max-wait-time-secs','4',topic,
                        'std_msgs/msg/String',json.dumps(dict(data=target))],check=True)
        return
    while True:
        print('\n1 停车打点  2 在录列表  3 删除在录点  4 保存地图\n'
              '5 两点标定＋独立检查  6 推算全部目标  7 导入候选节点  8 核验连边\n'
              '9 录入启动位姿  10 生成四个建塔操作位  11 添加已知目标  12 单位姿＋远点校验\n'
              '13 前天空 / 后双大地操作位  14 设置途经行为  0 退出')
        try:
            cmd = input('选择 > ').strip()
            if cmd=='0':
                break
            catalog = yaml.safe_load((cfg/'catalog.yaml').read_text())
            graph = json.loads(topo.read_text())
            starts = yaml.safe_load((cfg/'start_poses.yaml').read_text()) or {}
            if cmd=='1':
                options = ['L1_pick','L1_climb_in','L2_climb_out','L2_NW_work','L2_NE_work',
                           'L2_SW_work','L2_SE_work','中心操作位',start,*catalog['targets'],*graph['nodes'],'自定义']
                name = choose('停稳约一秒，选底盘目标',dict.fromkeys(options))
                live('record',input('点名 > ').strip() if name=='自定义' else name)
            elif cmd=='2':
                live('list')
            elif cmd=='3':
                name=choose('删除哪个点',live('list'))
                if input('输入 DELETE 确认 > ')=='DELETE':
                    live('delete',name)
            elif cmd=='4':
                subprocess.run([str(root/'save_map.sh'),folder.name],check=True)
            elif cmd=='5':
                survey(folder,catalog,graph,starts,limit)
            elif cmd in ('6','7'):
                targets=generate(folder,catalog,graph)
                for name,d in targets.items():
                    print(name,d['source'],'field / map [m,rad]')
                    for frame in ('field','map','measured_field'):
                        if frame in d:
                            print(frame,np.round(xyzrpy(transform(d[frame])),4))
                print('结果',folder/'candidates.json')
                if cmd=='7':
                    name=choose('选实测可用的候选节点',[k for k in targets if k not in graph['nodes']])
                    if input('已确认底盘可达和姿态正确？输入 ADD > ')=='ADD':
                        graph['nodes'][name]=targets[name]['field']
                        save_graph(topo,graph)
            elif cmd=='8':
                a=choose('起点',graph['nodes'])
                b=choose('终点',[n for n in graph['nodes'] if n!=a])
                d=transform(graph['nodes'][a])[:3,3]-transform(graph['nodes'][b])[:3,3]
                if abs(d[2])>.12 or np.linalg.norm(d[:2])<.01:
                    raise ValueError('仅允许同层且不重合的节点')
                if any({e['from'],e['to']}=={a,b} for e in graph['edges']):
                    raise ValueError('边已存在')
                if input(f'{a} ↔ {b} 已双向实测通行？输入 VERIFIED > ')=='VERIFIED':
                    for endpoint in (a,b):
                        if graph['nodes'][endpoint].get('transit') == 'pass':
                            graph['nodes'][endpoint]['transit'] = 'auto'
                            print(endpoint, '新增连边，转弯通过权限重置为 auto')
                    graph['edges'].append({'from':a,'to':b,'cost':float(np.linalg.norm(d[:2])),'verified':True})
                    save_graph(topo,graph)
            elif cmd in ('9','11'):
                name=start if cmd=='9' else input('目标名 > ').strip()
                if not name:
                    raise ValueError('点名为空')
                x,y,z,deg=numbers('field 下底盘中心 x y z（米） yaw（度）',4)
                values=[x,y,z,0.,0.,math.radians(deg)]
                path=cfg/('start_poses.yaml' if cmd=='9' else 'catalog.yaml')
                data=yaml.safe_load(path.read_text()) or {}
                if input(f'写入 {name} {values}（米、弧度）？输入 SAVE > ')=='SAVE':
                    (data if cmd=='9' else data['targets'])[name]=values
                    write_safe(path,yaml.safe_dump(data,allow_unicode=True),replace=True)
            elif cmd=='14':
                name = choose('选择中间节点', graph['nodes'])
                item = graph['nodes'][name]
                if 'operation' in item:
                    raise ValueError('夹爪操作位始终停车')
                print('当前', item.get('transit', 'auto'))
                mode = choose('auto 直线通过，pass 允许已核验的弯道通过，stop 停车',
                              ('auto','pass','stop'))
                if input('已核验该节点所有通行方向的转弯净空，输入 SAVE > ') == 'SAVE':
                    item['transit'] = mode
                    save_graph(topo,graph)
            elif cmd=='13':
                key = choose('操作目标', [*catalog['towers'], '自定义'])
                if key == '自定义':
                    prefix = input('目标名 > ').strip()
                    if not prefix or not prefix.replace('_','').isalnum():
                        raise ValueError('名称仅用字母、数字、中文和下划线')
                    target = numbers('field 目标 X Y 及底盘支撑面 Z（米）', 3)
                else:
                    prefix, target = 'L2_'+key, catalog['towers'][key]
                angle, = numbers('夹爪伸出方向相对 field +X 逆时针角度（度）', 1)
                tools = yaml.safe_load((cfg/'robot.yaml').read_text())['tools']
                options = {}
                for tool in ('sky', 'earth'):
                    name = prefix+'_'+tool
                    options[name] = operation_node(tools, tool, target, math.radians(angle))
                    print(name, '底盘 xyz/rpy（米、弧度）', xyzrpy(transform(options[name])))
                name = choose('只导入实测核验过的操作位', options)
                old = graph['nodes'].get(name)
                if old and 'operation' not in old:
                    raise ValueError('与已有普通节点同名')
                if old == options[name]:
                    print('操作位未变化')
                    continue
                graph['nodes'][name] = options[name]
                # Validate this replacement even when other tools await recalibration.
                operation_table(graph, tools, only=name)
                links = [e for e in graph['edges'] if name in (e['from'], e['to'])]
                print('将移除需重新核验的旧边', links)
                if input('已核对实测距离、朝向、净空，确认写入输入 SAVE > ') == 'SAVE':
                    graph['edges'] = [e for e in graph['edges'] if e not in links]
                    save_graph(topo, graph)
            elif cmd=='12':
                single_pose(folder,catalog,graph,starts,limit)
            elif cmd=='10':
                distance,deg=numbers('西北塔位中心至底盘中心实测距离（米）、停车时朝向塔心的 yaw（度）',2)
                targets=tower_targets(catalog['towers'],distance,math.radians(deg))
                print(yaml.safe_dump(targets))
                if input('仅生成对称候选，确认更新四个模板输入 SAVE > ')=='SAVE':
                    catalog['targets'].update(targets)
                    write_safe(cfg/'catalog.yaml',yaml.safe_dump(catalog,allow_unicode=True),replace=True)
            else:
                print('未知选项')
        except (OSError,ValueError,KeyError,TypeError,yaml.YAMLError,subprocess.CalledProcessError) as exc:
            print('本次操作未完成', exc)


if __name__=='__main__':
    try:
        main()
    except (EOFError, KeyboardInterrupt):
        print('退出')
