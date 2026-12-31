"""Hold the opponent at the improved policy and vary only our BR's action durations."""
import argparse
import csv
from pathlib import Path
from statistics import mean
from br_bringup.match import Match,BaselineMatch
from br_bringup.duel import Arena


def challenge(seed,side,policy,ratio):
    bots=[Match(),Match()]
    if policy=='base':
        bots[side]=BaselineMatch()
    arena=Arena(seed,bots)
    arena.bots[side].speed*=ratio
    arena.play()
    winner,rule=arena.winner()
    points=arena.score()
    return dict(seed=seed,side=side,policy=policy,ratio=ratio,us=points[side],opp=points[1-side],
                win=int(winner==side),draw=int(winner<0),stone=int(arena.stone==side),
                margin=points[side]-points[1-side],tie_rule=rule)


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--out',type=Path,required=True)
    parser.add_argument('--start',type=int,default=30000)
    parser.add_argument('--seeds',type=int,default=100)
    args=parser.parse_args()
    if args.seeds<=0:
        parser.error('must have at least one seed')
    args.out.mkdir(exist_ok=False,parents=True)
    summary=[]
    rows=[]
    for ratio in (1.,1.1):
        for policy in ('base','adaptive'):
            group=[]
            for seed in range(args.start,args.start+args.seeds):
                a,b=[challenge(seed,side,policy,ratio) for side in (0,1)]
                if policy=='adaptive' and ratio==1:
                    assert (a['us'],a['opp'])==(b['opp'],b['us'])
                    assert a['win']+b['win']+a['draw']==1
                group.extend([a,b])
            rows.extend(group)
            result=dict(policy=policy,ratio=ratio,games=len(group),
                        **{k:sum(r[k] for r in group) for k in ('win','draw','stone')},
                        **{k:round(mean(r[k] for r in group),3) for k in ('us','opp','margin')})
            print(result,flush=True)
            summary.append(result)
    for name,records in [('games',rows),('summary',summary)]:
        with (args.out/(name+'.csv')).open('x',newline='') as f:
            w=csv.DictWriter(f,fieldnames=records[0])
            w.writeheader()
            w.writerows(records)


if __name__=='__main__':
    main()
