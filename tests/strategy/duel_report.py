"""Build an offline, paired replay from a saved tournament, checking every selected score."""
import argparse
import csv
import json
from pathlib import Path
from tournament import game

NAMES={'balanced':'均衡型','builder':'自建型','raider':'翻塔型','high':'高台型','rush':'抢石型'}


def make(folder,output):
    config=json.loads((folder/'config.json').read_text())
    with (folder/'games.csv').open() as f:
        rows=list(csv.DictReader(f))
    pairs={}
    for row in rows:
        key=(row['style'],int(row['seed']),int(row['side']))
        pairs.setdefault(key,{})[row['policy']]=row
    samples=[]
    for style in NAMES:
        candidates=[k for k in pairs if k[0]==style]
        if not candidates:
            continue
        for tag,old,new in [('转胜','loss','win'),('转负','win','loss'),('两版均负','loss','loss'),('两版均胜','win','win')]:
            key=next((k for k in candidates if pairs[k]['base']['result']==old and
                      pairs[k]['adaptive']['result']==new),None)
            if not key:
                continue
            _,seed,side=key
            entry=dict(label=f'{NAMES[style]} · {tag} · {seed} / {side}',side=side)
            for version in ('base','adaptive'):
                result,arena=game(seed,style,side,version,True,config['pace'],config['fault'])
                assert all(str(v if v is not None else '')==pairs[key][version][k] for k,v in result.items())
                timeline=[]
                previous=None
                for frame in arena.frames:
                    bots=[[v['action'],v['target'],v['cargo'],v['qualified'],v['phase']] for v in frame['bots']]
                    state=[arena.history[frame['t']],frame['towers'],bots,frame['stone']]
                    if state!=previous:
                        timeline.append([frame['t'],*state])
                    previous=state
                timeline.append([180,arena.score(),{k:[v.lower,v.top,v.lifted] for k,v in arena.towers.items()},
                                 [['END','',b.cargo,b.brain.qualified,b.brain.phase] for b in arena.bots],arena.stone])
                entry[version]=dict(events=[[e['t'],e['side'],e['event'],e['detail']] for e in arena.trace],
                                    timeline=timeline,margin=result['margin'])
            samples.append(entry)
    text=Path(__file__).with_name('duel_view.html').read_text()
    assert samples
    output.write_text(text.replace('/*DATA*/[]',json.dumps(samples,ensure_ascii=False,separators=(',',':')).replace('<','\\u003c')))
    print('已核对并生成',len(samples),'组成对复盘',output)


if __name__=='__main__':
    p=argparse.ArgumentParser()
    p.add_argument('folder',type=Path)
    p.add_argument('--output',type=Path)
    args=p.parse_args()
    make(args.folder,args.output or args.folder/'replay.html')
