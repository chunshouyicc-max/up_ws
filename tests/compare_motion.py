"""Deterministic paired, pure-Python controller benchmark. No ROS nodes or hardware."""
import argparse
import csv
from itertools import product
import math
from pathlib import Path
from random import Random
from statistics import median
import subprocess
import sys
from types import ModuleType
import yaml

ROOT = Path(__file__).resolve().parents[1]
PKG = Path('src/multi_robot_navigation')
sys.path.insert(0, str(ROOT / PKG))
BASE = '3915f848456133e752f5ef1ddc506034fc9197c7'


def original(path):
    return subprocess.check_output(['git', 'show', f'{BASE}:{PKG}/{path}'], cwd=ROOT)


def baseline():
    # Only load this fixed, reviewed pure controller from the current repo history.
    module = ModuleType('original_omni')
    exec(compile(original('multi_robot_navigation/core/omni.py'), BASE, 'exec'), module.__dict__)
    return module, yaml.safe_load(original('config/nav_config.yaml'))


def run(module, config, route, continuous, gain=1., lag=0, noise=0., seed=0, trace=None):
    dt = config['NavController']['control_period']
    limits = config['LosController']
    rng = Random(seed)
    if continuous:
        from multi_robot_navigation.core.motion import BodyVelocity
        estimator = BodyVelocity()
        measured = None
    x = y = yaw = peak = cross = jerk = variation = 0.
    tick = 0
    zero = (0., 0., 0.)
    pending = [zero]*lag
    cmd = actual = accel = zero
    last_world = zero
    start = (0., 0.)
    done = False
    corners = len(route) > 1 and any(point[1] for point in route)
    goals = [route[-1]] if continuous else route
    for goal in goals:
        track = module.OmniLOS(start, goal, [], limits, dt, config['NavController']['arrive_n'],
                               **({'via': route[:-1]} if continuous else {}))
        cmd = zero
        for _ in range(round(60/dt)):
            tick += 1
            pose = (x, y+rng.gauss(0., noise), 0., yaw)
            if continuous:
                if tick % 2:
                    measured = estimator.update(round(tick*dt*1e9), (pose[0],pose[1],yaw))
                cmd, done = track.step(pose, cmd, tick, measured=measured)
            else:
                cmd, done = track.step(pose, cmd, tick)
            if done:
                cmd = zero  # _finish publishes an immediate stop.
            world = (*module.rotate(*cmd[:2], yaw), cmd[2])
            a = tuple((v-p)/dt for v, p in zip(world, last_world))
            jerk = max(jerk, math.dist(a[:2], accel[:2])/dt)
            if x < route[-1][0]-.30:
                variation += abs(world[1]-last_world[1])
            last_world, accel = world, a
            pending.append(cmd)
            vx, vy, w = pending.pop(0)
            actual = (vx, vy*gain, w)
            dx, dy = module.rotate(*actual[:2], yaw)
            peak = max(peak, math.hypot(dx, dy))
            if trace is not None:
                trace.append((tick*dt, math.hypot(dx,dy)))
            x += dx*dt
            y += dy*dt
            yaw = module.wrap(yaw + w*dt)
            cross = max(cross, min(abs(y), abs(x-route[0][0])) if corners else abs(y))
            if done:
                break
        if not done:
            break
        start = goal[:2]
    return dict(ok=int(done), seconds=tick*dt, peak=peak, cross=cross,
                final=math.hypot(x-goal[0], y-goal[1]), yaw_deg=abs(math.degrees(module.wrap(yaw-goal[3]))),
                peak_jerk=jerk, lateral_variation=variation)


def cases():
    for n in (1, 2, 3, 6):
        yield f'6m/{n}', [(6*i/n, 0., 0., 0.) for i in range(1, n+1)], {}
    yield 'corner', [(2., 0., 0., 0.), (2., 2., 0., 0.)], {}
    for gain, lag in product([.7, .75, .8, .85, .9, .95, 1.], range(5)):
        yield 'turn', [(3., 0., 0., math.pi/2)], dict(gain=gain, lag=lag)
    for seed in range(100):
        yield 'noise', [(3., 0., 0., 0.)], dict(noise=.01, lag=2, seed=seed)


def draw(rows, traces, output):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    plt.rcParams.update({'font.family': ['Noto Sans CJK JP', 'DejaVu Sans'],
                         'font.size': 11, 'axes.spines.top': False, 'axes.spines.right': False,
                         'axes.edgecolor': '#c1ccd6', 'text.color': '#163148',
                         'xtick.color': '#52677b', 'ytick.color': '#52677b'})
    fig, axes = plt.subplots(1, 2, figsize=(12, 4.6), layout='constrained')
    for label, version, color in [('基线 3915f84','before','#9f4d1e'), ('新版','after','#067573')]:
        axes[0].plot(*zip(*traces[version]), color=color, lw=2.4, label=label)
        medians = []
        for tick in range(5):
            values = [row['cross']*100 for row in rows if row['case']=='turn'
                      and row['version']==version and row['lag_ticks']==tick]
            medians.append(median(values))
        axes[1].plot(range(0,201,50), medians, 'o-', color=color, lw=2.4, label=label)
    for ax in axes:
        ax.grid(axis='y', color='#dbe5eb')
        ax.set_axisbelow(True)
        ax.set_ylim(bottom=0)
        ax.set_xlim(left=0)
        ax.legend(frameon=False, loc='upper right' if ax==axes[0] else 'upper left')
    axes[0].set_title('6 米直线，分为 6 条拓扑边', loc='left', pad=15, weight='bold')
    axes[1].set_title('3 米直行同步转身 90°，每档 7 种横移响应', loc='left', pad=15, weight='bold')
    axes[0].set(xlabel='时间 (s)', ylabel='仿真平移速度 (m/s)')
    axes[1].set(xlabel='执行延迟 (ms)', ylabel='峰值横向偏差的中位数 (cm)', xticks=range(0,201,50))
    fig.savefig(output, dpi=145)
    plt.close(fig)


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--baseline-only', action='store_true')
    p.add_argument('--output', type=Path, default=ROOT/'log/motion-comparison.csv')
    p.add_argument('--plot', type=Path, help='Optional PNG (matplotlib)')
    args = p.parse_args()
    if args.plot and args.baseline_only:
        p.error('--plot requires both versions')
    old, cfg = baseline()
    versions = [('before', old, cfg)]
    if not args.baseline_only:
        from multi_robot_navigation.core import omni
        new_cfg = yaml.safe_load((ROOT/PKG/'config/nav_config.yaml').read_text())
        for key in ('ax','ayaw','vx_max','wz_max'):
            assert cfg['LosController'][key] == new_cfg['LosController'][key], key
        assert cfg['NavController'] == new_cfg['NavController']
        versions.append(('after', omni, new_cfg))
    traces = {'before': [], 'after': []}
    rows = []
    for version, module, config in versions:
        for key, path, options in cases():
            trace = traces[version] if key=='6m/6' else None
            result = run(module, config, path, version == 'after', trace=trace, **options)
            rows.append(dict(version=version, case=key, gain=options.get('gain', 1.),
                             lag_ticks=options.get('lag', 0), noise=options.get('noise', 0.),
                             seed=options.get('seed', 0), **result))
        for key in dict.fromkeys(r['case'] for r in rows):
            group = [r for r in rows if r['case']==key and r['version']==version]
            metrics = ['seconds', 'cross', 'final', 'yaw_deg', 'peak_jerk', 'lateral_variation']
            print(version, key, f"n={len(group)}", *(f'{k}={median(r[k] for r in group):.4f}' for k in metrics),
                  f"max_cross={max(r['cross'] for r in group):.4f}", 'fail=', sum(1-r['ok'] for r in group))
    args.output.parent.mkdir(parents=True, exist_ok=True)
    with args.output.open('w', newline='') as f:
        writer = csv.DictWriter(f, fieldnames=rows[0])
        writer.writeheader()
        writer.writerows(rows)
    if args.plot:
        draw(rows, traces, args.plot)
    if any(not r['ok'] for r in rows):
        raise SystemExit('Did not converge within 60 s per segment')


if __name__ == '__main__':
    main()
