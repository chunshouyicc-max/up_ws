"""Independently check tournament CSV accounting, pair coverage and recorded replays."""
from collections import Counter
from pathlib import Path
import csv
import json
import sys
from duel_report import NAMES


def read(file):
    with file.open() as stream:
        return list(csv.DictReader(stream))


def audit(folder):
    cfg=json.loads((folder/'config.json').read_text())
    rows=read(folder/'games.csv')
    styles=[cfg['rival']] if cfg['rival'] else list(NAMES)
    keys={(style,str(seed),str(side),version)
          for style in styles for seed in range(cfg['start'],cfg['start']+cfg['seeds'])
          for side in (0,1) for version in ('base','adaptive')}
    assert len(rows)==len(keys)
    lookup={}
    for row in rows:
        key=tuple(row[k] for k in ('style','seed','side','policy'))
        keys.remove(key)
        lookup[key]=row
        assert int(row['margin'])==int(row['us'])-int(row['opp'])
        if int(row['margin']):
            assert row['result']==('win' if int(row['margin'])>0 else 'loss')
        assert bool(row['loss_reason'])==(row['result']=='loss')
        for side in ('us','opp'):
            assert int(row[side])==sum(int(row[side+'_'+k]) for k in ('lower','tops','tr','stone'))
            assert int(row[side+'_stone'])==(250 if row['stone']==side else 0)
            if row['stone']==side:
                assert 0<=int(row[side+'_qual'])<=float(row['stone_at'])<=180
        if row['style']=='balanced' and row['policy']=='base':
            other=(row['style'],row['seed'],str(1-int(row['side'])),row['policy'])
            if other in lookup:
                assert row['us']==lookup[other]['opp'] and row['opp']==lookup[other]['us']
    assert not keys
    for summary in read(folder/'summary.csv'):
        group=[r for r in rows if r['policy']==summary['policy'] and summary['style'] in ('all',r['style'])]
        assert len(group)==int(summary['n'])
        assert sum(x['result']=='win' for x in group)==int(summary['wins'])
        for k in ('us','opp','margin'):
            assert abs(sum(int(x[k]) for x in group)/len(group)-float(summary[k]))<.00051
    for style in styles:
        for version in ('base','adaptive'):
            data=json.loads((folder/f'{style}-{version}.json').read_text())
            assert [v['t'] for v in data['frames']]==list(range(180))
            assert len(data['score_by_second'])==180
            assert data['trace'][-1]['t']==180
            assert all(v['t']<180 for v in data['trace'] if v['event']!='END')
    adaptive=[r for r in rows if r['policy']=='adaptive']
    losses=[r for r in adaptive if r['result']=='loss']
    print(folder,len(rows),'games, paired and score checks passed')
    print('adaptive losses',len(losses),Counter(x['loss_reason'] for x in losses))
    print('stone timing',Counter(x['stone_loss'] for x in losses))
    print('forced retries in losses',sum(int(x['us_forced'])>0 for x in losses))
    print('long holds in losses',sum(int(x['us_HOLD'])>=20 for x in losses))


if __name__=='__main__':
    for folder in sys.argv[1:]:
        audit(Path(folder))
