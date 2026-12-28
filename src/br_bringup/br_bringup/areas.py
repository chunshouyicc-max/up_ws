"""Commission local planning per site and team, without writing the SLAM map."""
import os
from pathlib import Path

import yaml

from multi_robot_navigation.core.arena import Arena


def location(root, site, team):
    if site not in ('school','test','match') or team not in ('red','blue'):
        raise ValueError('核对 SITE 与 TEAM')
    return root/'field'/'areas'/f'{site}_{team}.yaml'


def profile(root, site, team, payload):
    file = location(root,site,team)
    if not file.exists():
        return None
    data = yaml.safe_load(file.read_text())
    if not isinstance(data,dict) or data.get('site') != site or data.get('team') != team or data.get('verified') is not True:
        raise ValueError(f'{file} 场地、队色或核验标志无效')
    robot = yaml.safe_load((root/'field/robot.yaml').read_text())
    footprint = robot['footprints'][payload]
    if not footprint:
        raise ValueError(f'请先实测 {payload} 含夹爪和载荷的外廓')
    model = yaml.safe_load((root/'field/arena_v4.yaml').read_text())
    if not isinstance(data.get('levels'),dict):
        raise ValueError('请按层填写 levels')
    for key, survey in data['levels'].items():
        if not isinstance(survey,dict) or 'bounds' not in survey or set(survey)-{'bounds','exclude'}:
            raise ValueError(f'{key} 需要 bounds 和可选的 exclude，请核对拼写')
    if payload != 'empty' and 'ground' in data['levels']:
        data['levels'].pop('ground')
    config = dict(team=team, model=model, levels=data['levels'], footprint=footprint)
    Arena(config)
    return config


def main():
    root = Path(os.environ['UP_WS'])
    site,team = os.environ['BR_SITE'],os.environ['BR_TEAM']
    active = location(root,site,team)
    draft = active.with_suffix('.draft.yaml')
    active.parent.mkdir(exist_ok=True)
    if active.exists():
        area = profile(root,site,team,os.environ.get('BR_PAYLOAD','empty'))
        print('已核验配置可读取',active)
        print('生效楼层', ', '.join(area['levels']), '外廓 [前,后,左,右]', area['footprint'])
        return
    if not draft.exists():
        box = [None]*4
        data = dict(site=site,team=team,verified=False,
                    levels={k:dict(bounds=box.copy(),exclude=[]) for k in ('ground','l1','l2')})
        with draft.open('x') as f:
            f.write('# 仅保留实测楼层，改成实际支撑范围 [xmin,ymin,xmax,ymax]，扣除缺失地板等。\n')
            yaml.safe_dump(data,f,sort_keys=False)
    print('草稿',draft,'实测后设 verified: true 并改名为',active)
    print('当前只启用已核验拓扑路线预览，不允许离开已核验路线绕行。')


if __name__ == '__main__':
    try:
        main()
    except (ValueError, KeyError, TypeError, OSError, yaml.YAMLError) as exc:
        raise SystemExit(f'边界配置检查失败 {exc}')
