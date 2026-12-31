"""Shared arena, score audit, tactical ranking and deterministic replay."""
from dataclasses import replace
import pytest
from br_bringup.match import Match, BaselineMatch, Frame, Budget, UPPER, PUBLIC
from br_bringup.duel import Arena, Rival, RIVALS, Tower, site
from tournament import game, loss_reason, paired, summarize


def arena():
    return Arena(0,[Match(),Match()],trace=True)


def test_scoring_ownership_and_ties():
    a=arena()
    a.towers['N']=Tower(0,1)
    a.towers['NE']=Tower(1,0)
    assert a.score()==[110,100]
    a.towers['N'].lifted=True
    assert a.score()==[110,60]
    a.towers['N']=Tower(0,0)
    assert a.score()==[150,60]  # flip gains 80 differential; lower ownership stays
    a.stone=1
    assert a.score()==[150,310]
    a.bots[0].stats['tr']=160
    assert a.winner()==(1,'stone')
    b=arena()
    assert b.winner()==(-1,'draw')
    b.towers['N']=Tower(0,1)
    b.bots[0].stats['tr']=10
    assert b.winner()==(1,'colors')
    b.towers['N']=Tower()
    b.towers['NW']=Tower(1,-1)
    b.bots[0].stats['tr']=60
    assert b.winner()==(1,'upper_count')


def test_access_and_exclusive_zones():
    a=arena()
    a.locks={'L1':1,'NE':0}
    f=a.frame(0,a.score())
    assert 'L1' not in f.clear and 'NE' in f.clear and 'SE' in f.clear
    assert all(not a.bots[0].brain.allowed(f,s) for s in PUBLIC)
    assert site(0,'A')!=site(1,'A')
    assert site(0,'S')==site(1,'S')
    assert 'NE' not in a.frame(1,a.score()).clear


@pytest.mark.parametrize('style',RIVALS)
def test_full_game_and_replay(style):
    r,a=game(13,style,1,'adaptive',True)
    other,b=game(13,style,1,'adaptive',True)
    assert r==other and a.trace==b.trace and a.frames==b.frames
    assert [s['t'] for s in a.frames]==list(range(180))
    assert a.tick==180 and all(b.brain.phase=='END' for b in a.bots)
    assert all(x['event']=='END' for x in a.trace[-2:])
    assert r['us']==sum(r['us_'+k] for k in ('tr','lower','tops','stone'))
    assert r['opp']==sum(r['opp_'+k] for k in ('tr','lower','tops','stone'))
    assert r['us_stone']+r['opp_stone'] in (0,250)
    assert sum(x['event']=='DONE' and x['detail']=='DELIVER CENTER' for x in a.trace)<=1
    for t in a.frames:
        assert all(top<0 or lower>=0 for lower,top,lifted in t['towers'].values())
        for i,bot in enumerate(t['bots']):
            if bot['cargo']=='stone':
                assert bot['qualified']
            if bot['cargo']=='lifted':
                target=bot['target']
                assert t['locks']['L1' if target in PUBLIC else target]==i
                assert t['towers'][target][2]


def test_forced_retry_always_waits_and_keeps_clock():
    a=Arena(13,[Match(),Match()],trace=True,fault=1.).play()
    assert a.tick==180 and a.stone<0
    for i in range(2):
        events=[e for e in a.trace if e['side']==i]
        assert any(e['event']=='RESTART' for e in events)
        for n,e in enumerate(events):
            if e['event']=='RESTART':
                placed=next(x for x in reversed(events[:n]) if x['event']=='PLACED')
                assert e['t']-placed['t']>=15 and e['detail']=='L1'


def test_bounded_wait_is_not_a_permanent_block():
    m=Match()
    f=Frame(t=0,safe=True,permit=True,homed=True,cargo='empty')
    m.step(f,'START')
    f=replace(f,t=10,on_l1=True,towers={'A':'ours','S':'vacant'},clear=('L1',),
              supply=('pair',),opponent_pair=True)
    assert m.step(f,'ACK',1).action=='OBSERVE'
    assert m.step(replace(f,t=21)).action=='OBSERVE'
    assert m.step(replace(f,t=22)).action=='GET_PAIR'


def test_avoid_contested_tower_and_no_illegal_upper_release():
    m=Match()
    f=Frame(t=0,safe=True,permit=True,homed=True,cargo='empty')
    m.step(f,'START')
    f=replace(f,t=10,on_l1=True,towers={'A':'ours','N':'pair','S':'pair'},clear=('L1',),
              supply=('top',),threat=('S',))
    assert m.step(f,'ACK',1).target=='N'
    g=replace(f,t=13,cargo='top',detached=True,towers={'NE':'pair'},clear=('NE',),upper_route=True)
    assert m.step(g,'ACK',2).target=='NE'
    # Planning a climb cannot certify actual presence on L2.
    assert m.step(replace(g,t=29,towers={'NE':'ours'},cargo='empty'),'ACK',3).action=='STOP'


def test_symmetric_baseline_and_summary():
    rows=[]
    for seed in range(3):
        for role in (0,1):
            for version in ('base','adaptive'):
                row,_=game(seed,'balanced',role,version)
                rows.append(row)
    for n in range(0,len(rows),4):
        assert rows[n]['us']==rows[n+2]['opp']
        assert rows[n]['opp']==rows[n+2]['us']
    assert all(r['n']==6 for r in summarize(rows,['balanced']))
    assert len(paired(rows,['balanced']))==2
    for r in rows:
        assert bool(loss_reason(r))==(r['result']=='loss')


def test_same_brain_cannot_control_both_sides():
    obj=BaselineMatch()
    with pytest.raises(ValueError):
        Arena(0,[obj,obj])


def test_yield_in_last_fractional_second_precedes_whistle():
    row,arena=game(20041,'raider',0,'base',trace=True,pace=1.2,fault=.07)
    assert any(e['event']=='YIELD' and 179<e['t']<180 for e in arena.trace)
    assert arena.trace[-1]['event']=='END' and arena.trace[-1]['t']==180
    assert all(e['t']<180 for e in arena.trace if e['event']!='END')
