"""One-factor sensitivity on top of a 10% slower BR, against the same adaptive rival."""
import csv
from pathlib import Path
import argparse
from statistics import mean
from br_bringup.duel import Arena
from br_bringup.match import Match

GROUPS={'none':(), 'entry':('ENTER',), 'pickup':('GET_PAIR','GET_TOP'),
        'build':('PLACE','CAP'), 'flip':('LIFT','RETURN'),
        'stone':('RECEIVE','DELIVER')}


class Trial(Arena):
    def start_job(self,i,d):
        prior=self.bots[i].speed
        if i==self.side and d.action in GROUPS[self.group]:
            self.bots[i].speed/=1.1
        try:
            super().start_job(i,d)
        finally:
            self.bots[i].speed=prior


def run(folder):
    folder.mkdir(exist_ok=False,parents=True)
    results=[]
    stats=[]
    ref={}
    for group in GROUPS:
        rows=[]
        for seed in range(30000,30100):
            for side in (0,1):
                world=Trial(seed,[Match(),Match()])
                world.side,world.group=side,group
                world.bots[side].speed*=1.1
                world.play()
                win=int(world.winner()[0]==side)
                if group=='none':
                    ref[seed,side]=win
                points=world.score()
                rows.append(dict(group=group,seed=seed,side=side,us=points[side],opp=points[1-side],
                                 win=win,stone=int(world.stone==side),delta=win-ref[seed,side]))
        stat=dict(group=group,n=len(rows),wins=sum(r['win'] for r in rows),
                  gained=sum(r['delta']==1 for r in rows),lost=sum(r['delta']==-1 for r in rows),
                  stones=sum(r['stone'] for r in rows),margin=mean(r['us']-r['opp'] for r in rows))
        print(stat,flush=True)
        stats.append(stat)
        results.extend(rows)
    for file,records in [('games.csv',results),('summary.csv',stats)]:
        with (folder/file).open('x',newline='') as stream:
            writer=csv.DictWriter(stream,fieldnames=records[0])
            writer.writeheader()
            writer.writerows(records)


if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('--out',type=Path,required=True)
    run(parser.parse_args().out)
