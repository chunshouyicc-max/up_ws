"""Synthetic load only. No sensor, robot, network, or time-based pass threshold."""
from pathlib import Path
import time

import numpy as np
import yaml
from rclpy.time import Time
from sensor_msgs_py.point_cloud2 import read_points_numpy

from multi_robot_navigation.core.arena import Arena
from multi_robot_navigation.core.bypass import decide
from multi_robot_navigation.core.cloud import classify, clean
from multi_robot_navigation.core.local_grid import MovingReturns
from multi_robot_navigation.core.motion import ScanHistory
from multi_robot_navigation.core.sweep import approach_limit, blocked
from multi_robot_navigation.scripts.perception import make_cloud


def benchmark(camera):
    path = Path(__file__).resolve().parents[2]/'field/arena_v4.yaml'
    arena = Arena(dict(team='red',footprint=[.35]*4,model=yaml.safe_load(path.read_text()),
                       levels={'ground':{'bounds':[-5.5,-5.5,5.5,5.5]}}))
    start, end = (-4.75,-4.66,0.,0.), (-2.5,-4.66,0.,0.)
    rng = np.random.default_rng(73)
    ground = np.mgrid[-3:3:.06,-3:3:.06].reshape(2,-1).T
    xy = rng.uniform(-3,3,(12000,2))
    xy = xy[np.max(abs(xy),axis=1)>1.2]
    lidar = np.vstack((np.column_stack((ground,rng.normal(0,.004,len(ground)))),
                       np.column_stack((xy,rng.uniform(.2,1.,len(xy)))))).astype('f4')
    depth = rng.uniform(-1,1,(307200,3)).astype('f4')
    depth[:,2] += 1.2
    depth[:,0] += 1.8
    moving = MovingReturns()
    memory = ScanHistory(.4)
    terrain = ScanHistory(.65,cell=.08,limit=11000)
    zero = (0.,0.,0.)
    stamp = Time().to_msg()
    elapsed = []
    for i in range(37):
        times = [time.perf_counter()]
        near = clean(lidar,np.eye(4))
        optical = clean(depth,np.eye(4),optical=True) if camera else None
        points,_ = classify(near,optical)
        msg = make_cloud(points,stamp)
        times.append(time.perf_counter())
        cloud = read_points_numpy(msg,field_names=['x','y','z','intensity'])
        hits = cloud[cloud[:,3]!=0,:2]
        support = cloud[cloud[:,3]==0,:2]
        now = 100000000*i
        moving.update(hits,zero,now)
        memory.add(now,hits,zero)
        terrain.add(now,support,zero)
        full = np.concatenate((hits,memory.query(now,zero)))
        floor = terrain.query(now,zero)
        times.append(time.perf_counter())
        arena.sweep(start,(.3,0,.1),full)
        blocked(full,.3,0,.1)
        approach_limit(full,.3,0,.2)
        times.append(time.perf_counter())
        decide(arena,start,end,full,floor)
        times.append(time.perf_counter())
        elapsed.append(np.diff(times)*1000)
    print(f'输入雷达 {len(lidar)}，深度 {len(depth) if camera else 0}，35 帧计时，单位 ms')
    print('阶段                  P50      P95      MAX')
    for name, values in zip(('perception','decode+history','sweep','grid'),
                            np.percentile(elapsed[2:],[50,95,100],axis=0).T):
        print(f'{name:16s}',*(f'{v:8.2f}' for v in values))


if __name__=='__main__':
    benchmark(False)
    benchmark(True)
