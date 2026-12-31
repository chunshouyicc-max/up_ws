"""Replay tactical snapshots. No ROS, keyboard control or actuators."""
import argparse
from dataclasses import asdict
import json
from pathlib import Path

from br_bringup.match import Match
from scenarios import SCENARIOS

ACTIONS=dict(ENTER='空载登台',GET_PAIR='取双大地',PLACE='放双大地',GET_TOP='取单顶',
             CAP='封顶',LIFT='抬起原顶',RETURN='翻回原塔',WAIT_STONE='空手等石',
             RECEIVE='直接接石',DELIVER='送石至中央',OBSERVE='观察待选',WAIT='等待',
             HOLD='保持并核实',STOP='停机',LOCK='锁停',HOME='空爪回零',STOP_REPLAN='停下重选',
             REQUEST_RETRY='申请重试清石',CONTINUE='保持当前任务')
CARGO=dict(empty='空',pair='双大地',top='单顶',lifted='翻起的顶',stone='石',unknown='未知')
STAGES={'vacant':'空','single':'单层','pair':'两层','ours':'己顶','theirs':'敌顶'}
CENTER={'open':'空','theirs':'敌首放','ours':'己首放','unknown':'未知'}


def run(steps):
    m=Match()
    records=[]
    for f,event,expected in steps:
        token=0
        if event=='DONE':
            if not m.pending:
                raise AssertionError(f'{f.t} s 无活动任务，不能发完成事件')
            token=m.pending.token
        elif event.startswith('OLD:'):
            token=int(event[4:])
        before=m.phase
        count=len(m.completed)
        d=m.step(f,'ACK' if token else event,token)
        actual=(d.action,d.target,m.qualified,m.phase)
        valid=actual==expected
        if event.startswith('OLD:'):
            valid &= (len(m.completed)==count and m.pending is not None
                      and m.pending.token!=token and m.origin==d.target)
        if event=='DONE':
            valid &= len(m.completed)==count+1 and m.completed[-1].token==token
        if before in ('RETRY','RESTART') and event!='RESTART':
            valid &= d.token==0
        if m.phase=='END':
            valid &= m.pending is None and not d.token
        records.append(dict(elapsed=f.t,left=180-f.t,event=event,ack=token,phase_before=before,
                            phase=m.phase,frame=asdict(f),decision=asdict(d),qualified=m.qualified,
                            qualification=m.qualification,origin=m.origin,first_stone=m.first_stone,
                            completed=[x.token for x in m.completed],expected=expected,passed=bool(valid)))
    return records


def describe(r):
    f=r['frame']
    towers=' '.join(s+'·'+STAGES[x] for s,x in f['towers'].items())
    notes=[towers] if towers else []
    if f['supply']:
        notes.append('可取'+'、'.join(CARGO[x] for x in f['supply']))
    if f['stone_ready']:
        notes.append('石可交接')
    if f['central']!='open':
        notes.append(CENTER[f['central']])
    if f['lead']:
        notes.append(f"分差 {f['lead']:+}")
    if f['threat']:
        notes.append('反翻风险 '+'、'.join(f['threat']))
    if any(k in ('N','S') for k in f['towers']):
        notes.append('公共区可入' if 'L1' in f['clear'] else '公共区未放行')
    if f['zone']:
        notes.append('回区 '+f['zone'])
    if f['retained']:
        notes.append('已确认可保留')
    if f['on_l2']:
        notes.append('整车在 L2')
    if f['permit']:
        notes.append('已许可')
    if not f['homed']:
        notes.append('未归位')
    if f['blocked']:
        notes.append('不可达 '+'、'.join(f['blocked']))
    return '，'.join(notes) or '—'


def render(results):
    lines=['# BR 整场决策仿真｜M01～M12','',
           '输入来自脚本化场景。时间、物料到达、塔况、动作回执和估计分差均为模拟值。每条分支从新的比赛状态开始。M01 覆盖 180 秒，其余在关键决策处结束。','',
           'A、A2 是己方专属塔，N、S 是 L1 北、南公共塔，NW 等为 L2 塔。表中“未放行”包括对方机构未退出和优先权不明。只用当帧已确认的塔况判断资格。','',
           'DONE 为模拟当前任务动作完成及实物复核，OLD 为旧编号回执。# 是新任务号，保持、等待和停机不创建任务。表中“通过”要求动作、目标、资格、状态与预期逐项相符，并检查回执和中断约束。','',
           '| 场景 | 分支数 | 通过步数 / 总数 | 结果 |','|---|---:|---:|---|']
    for key,branches in results.items():
        allrows=[r for branch in branches.values() for r in branch]
        n=sum(r['passed'] for r in allrows)
        lines.append(f"| {key} {SCENARIOS[key][0]} | {len(branches)} | {n}/{len(allrows)} | {'通过' if n==len(allrows) else '失败'} |")
    for key,branches in results.items():
        lines+=['','## '+key+' '+SCENARIOS[key][0]]
        for title,records in branches.items():
            lines+=['','### '+title,'','| 余秒 | 事件 | 持物 | 观测 | 状态 / 资格 | 决策 | 依据 | 检查 |',
                    '|---:|---|---|---|---|---|---|---|']
            for r in records:
                d=r['decision']
                action=ACTIONS[d['action']]+' '+d['target']+(f" #{d['token']}" if d['token'] else '')
                event=r['event']+(f" #{r['ack']}" if r['event']=='DONE' else '')
                fields=[format(r['left'],'.6g'),event,CARGO[r['frame']['cargo']],describe(r),
                        r['phase']+(' / 已获' if r['qualified'] else ' / 未获'),
                        action,d['why'],'通过' if r['passed'] else '失败，应为 '+str(r['expected'])]
                lines.append('| '+' | '.join(fields)+' |')
    return '\n'.join(lines)+'\n'


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('case',nargs='?',choices=list(SCENARIOS))
    p.add_argument('--out',type=Path,help='生成 Markdown 和 JSON 记录的目录')
    args=p.parse_args()
    results={}
    for key,(description,branches) in SCENARIOS.items():
        if args.case and args.case!=key:
            continue
        results[key]={}
        for title,steps in branches.items():
            records=run(steps)
            results[key][title]=records
            passed=sum(r['passed'] for r in records)
            print(f'{key} {title} {passed}/{len(records)}',
                  ' → '.join((r['decision']['action']+' '+r['decision']['target']).strip() for r in records))
    if args.out:
        args.out.mkdir(exist_ok=True,parents=True)
        (args.out/'match.md').write_text(render(results))
        (args.out/'match.json').write_text(json.dumps(results,ensure_ascii=False,indent=2)+'\n')
    records=[r for b in results.values() for v in b.values() for r in v]
    print(len(results),'个场景',sum(len(b) for b in results.values()),'条分支',
          sum(r['passed'] for r in records),'/',len(records),'步通过')
    if not all(r['passed'] for r in records):
        raise SystemExit(1)


if __name__=='__main__':
    main()
