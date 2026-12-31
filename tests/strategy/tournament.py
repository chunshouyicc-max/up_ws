"""Reproducible paired tournament. No ROS runtime, hardware or network."""
import argparse
import csv
import json
from pathlib import Path
from collections import Counter,defaultdict
from statistics import mean
from random import Random

from br_bringup.duel import Arena,Rival,RIVALS
from br_bringup.match import Match,BaselineMatch,Budget

POLICIES={'base':BaselineMatch,'adaptive':Match}


def game(seed,style,side,policy,trace=False,pace=1.,fault=.035):
    me=POLICIES[policy]()
    enemy=Rival(style,Budget())
    a=Arena(seed,[enemy,me] if side else [me,enemy],trace,pace,fault).play()
    win,rule=a.winner()
    row=dict(seed=seed,style=style,side=side,policy=policy,
             result='draw' if win<0 else 'win' if win==side else 'loss',tie_rule=rule,
             stone='none' if a.stone<0 else 'us' if a.stone==side else 'opp',
             stone_at=a.stone_time)
    for who,i in [('us',side),('opp',1-side)]:
        b=a.bots[i]
        assert b.brain.phase=='END'
        row[who]=a.score()[i]
        row[who+'_qual']=b.qualified_at
        p=a.breakdown()[i]
        for k in ('tr','lower','tops','stone'):
            row[who+'_'+k]=p[k]
        for k in ('placed','capped','flipped','conflict','forced','cleanup','HOLD','WAIT_STONE','OBSERVE','unfinished'):
            row[who+'_'+k]=b.stats[k]
    row['margin']=row['us']-row['opp']
    row['loss_reason']=loss_reason(row)
    row['stone_loss']=''
    if row['result']=='loss' and row['stone']=='opp':
        if row['us_qual']<0 or row['us_qual']>=row['stone_at']:
            row['stone_loss']='not_ready_at_first'
        elif row['us_qual']>row['opp_qual']:
            row['stone_loss']='later_qualification'
        else:
            row['stone_loss']='handoff_or_delivery'
    return row,a


def loss_reason(r):
    if r['result']!='loss':
        return ''
    if r['margin']==0:
        return 'tie_break'
    if r['stone']=='opp' and r['margin']+250>=0:
        return 'stone_decisive'
    differences={k:r['opp_'+k]-r['us_'+k] for k in ['lower','tops','tr']}
    return max(differences,key=differences.get)


def write(folder,name,rows):
    with (folder/name).open('w',newline='') as file:
        w=csv.DictWriter(file,fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)


def summarize(rows,styles):
    agg=[]
    for style in (*styles,'all'):
        for policy in POLICIES:
            group=[r for r in rows if r['policy']==policy and (style=='all' or r['style']==style)]
            n=len(group)
            counts=Counter(r['result'] for r in group)
            reasons=Counter(r['loss_reason'] for r in group)
            summary=dict(style=style,policy=policy,n=n,wins=counts['win'],losses=counts['loss'],
                         draws=counts['draw'],pct=round(100*counts['win']/n,3),
                         stones=sum(r['stone']=='us' for r in group),
                         enemy_stones=sum(r['stone']=='opp' for r in group),
                         qualified=sum(r['us_qual']>=0 for r in group))
            for k in ('us','opp','margin','us_tr','us_lower','us_tops','us_stone','us_placed','us_capped',
                      'us_flipped','us_conflict','us_forced','us_HOLD','us_WAIT_STONE','us_OBSERVE',
                      'us_unfinished','opp_flipped','opp_capped','opp_placed'):
                summary[k]=round(mean(r[k] for r in group),3)
            for k in ('stone_decisive','lower','tops','tr','tie_break'):
                summary[k]=reasons[k]
            assert sum(summary[k] for k in ('stone_decisive','lower','tops','tr','tie_break'))==counts['loss']
            agg.append(summary)
    return agg


def paired(rows,styles):
    pairs={}
    for r in rows:
        pairs.setdefault((r['style'],r['seed'],r['side']),{})[r['policy']]=r
    results=[]
    for style in (*styles,'all'):
        clusters=defaultdict(list)
        recovered=lost=0
        for (s,seed,_),p in pairs.items():
            if style!='all' and style!=s:
                continue
            delta=int(p['adaptive']['result']=='win')-int(p['base']['result']=='win')
            clusters[seed].append(delta)
            recovered+=delta==1
            lost+=delta==-1
        d=[mean(v)*100 for v in clusters.values()]
        rng=Random(772)
        dist=sorted(sum(rng.choices(d,k=len(d)))/len(d) for _ in range(1000))
        results.append(dict(style=style,gained=recovered,lost=lost,delta_pp=round(mean(d),2),
                            low=round(dist[24],2),high=round(dist[974],2)))
    return results


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--start',type=int,default=0)
    parser.add_argument('--seeds',type=int,default=40)
    parser.add_argument('--out',type=Path,required=True)
    parser.add_argument('--pace',type=float,default=1.)
    parser.add_argument('--fault',type=float,default=.035)
    parser.add_argument('--rival',choices=RIVALS)
    args=parser.parse_args()
    if args.seeds<=0 or not .5<=args.pace<=2 or not 0<=args.fault<=1:
        parser.error('invalid simulation range')
    args.out.mkdir(parents=True,exist_ok=False)
    styles=(args.rival,) if args.rival else RIVALS
    rows=[]
    for s in styles:
        for seed in range(args.start,args.start+args.seeds):
            for side in (0,1):
                for policy in POLICIES:
                    trace=seed==args.start and side==0
                    r,a=game(seed,s,side,policy,trace,args.pace,args.fault)
                    rows.append(r)
                    if trace:
                        data=dict(result=r,trace=a.trace,score_by_second=a.history,frames=a.frames)
                        (args.out/f'{s}-{policy}.json').write_text(json.dumps(data,ensure_ascii=False,indent=2))
        print('completed',s,flush=True)
    write(args.out,'games.csv',rows)
    summary=summarize(rows,styles)
    write(args.out,'summary.csv',summary)
    write(args.out,'paired.csv',paired(rows,styles))
    (args.out/'config.json').write_text(json.dumps(vars(args),default=str,indent=2))
    for r in summary:
        print(r['style'],r['policy'],r['pct'],r['us'],r['opp'],r['stones'],r['enemy_stones'])

if __name__=='__main__':
    main()
