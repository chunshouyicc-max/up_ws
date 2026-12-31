from dataclasses import replace
import pytest
from br_bringup.match import Match, Budget
from scenarios import SCENARIOS, START, ENTRY, step, OPEN
from simulate import run


@pytest.mark.parametrize('key', [f'M{i:02d}' for i in range(1,13)])
def test_opposition(key):
    branches=SCENARIOS[key][1]
    assert branches
    for label,steps in branches.items():
        trace=run(steps)
        assert len(trace)==len(steps)>0
        for r in trace:
            assert r['passed'], (key,label,r)
        if key=='M01':
            assert trace[-1]['completed']==list(range(1,16))
            assert trace[-1]['first_stone']=='ours'
        if key=='M07':
            assert trace[3]['decision']['target']=='N'
            assert 3 not in trace[-1]['completed']
            assert all(not r['decision']['token'] for r in trace[4:10])
        if key=='M12':
            assert trace[-2]['origin']=='N'
            assert trace[-2]['completed']==[1,2]
            assert trace[-1]['completed']==[1,2,4]


def active(budget=Budget()):
    m=Match(budget)
    m.step(START[0],'START')
    m.step(ENTRY[0],'ACK',1)
    assert m.visited
    return m


def frame(**kwargs):
    return replace(ENTRY[0],t=20,**kwargs)


def test_stale_and_incomplete_evidence():
    m=active()
    f=frame(towers={'A':'ours','N':'ours'},stale=True)
    assert m.step(f).action=='STOP' and not m.qualified
    assert m.step(replace(f,stale=False)).action=='LOCK'
    assert m.step(replace(f,stale=False,permit=True),'RESUME').action=='WAIT_STONE'
    assert m.qualified and m.qualification==(20,('A','N'))


def test_unknown_occupancy_cannot_be_overridden_by_real_cargo():
    f=frame(towers={'N':'pair'},cargo='top')
    m=active()
    assert m.step(f).action=='HOLD'
    assert m.step(replace(f,clear=OPEN)).action=='CAP'
    assert m.step(f).action=='STOP_REPLAN'
    assert m.step(f,'ACK',2).action=='HOLD'
    assert len(m.completed)==1


def test_upper_tower_and_mechanical_interlocks():
    f=frame(towers={'NW':'theirs'},clear=('NW',))
    assert active().step(f).action=='OBSERVE'
    f=replace(f,on_l2=True)
    assert active().step(f).action=='LIFT'
    assert active(Budget(flip_enabled=False)).step(f).action=='OBSERVE'
    assert active(Budget(upper_enabled=False)).step(f).action=='OBSERVE'
    assert active().step(replace(f,towers={'enemy_private':'theirs'})).action=='OBSERVE'


def test_ack_requires_physical_evidence():
    m=active()
    f=frame(towers={'N':'pair'},clear=OPEN,supply=('top',))
    task=m.step(f)
    assert task.action=='GET_TOP'
    assert m.step(replace(f,cargo='top',detached=False),'ACK',task.token).action=='STOP'
    assert m.phase=='PAUSED' and len(m.completed)==1


def test_pause_before_lift_ack_keeps_original_site():
    m=active()
    f=frame(towers={'S':'theirs'},clear=OPEN)
    assert m.step(f).action=='LIFT'
    lifted=replace(f,towers={'N':'pair','S':'pair'},cargo='lifted')
    m.step(lifted,'PAUSE')
    assert m.origin=='S'
    d=m.step(replace(lifted,permit=True),'RESUME')
    assert (d.action,d.target)==('RETURN','S')


def test_qualification_and_penalty_survive_retry():
    m=active()
    f=frame(towers={'A':'ours','S':'ours'})
    m.step(f)
    m.step(f,'FORCED')
    g=replace(f,t=27,towers={},permit=True,zone='L1')
    m.step(g,'PLACED')
    assert m.step(replace(g,t=41.99),'RESTART').action=='WAIT'
    assert m.step(replace(g,t=42),'RESTART').action=='WAIT_STONE'
    assert m.qualified and m.first_stone==''
    assert m.step(replace(g,t=180)).action=='STOP'
    assert m.phase=='END'


def test_cargo_not_retained_automatically():
    m=active()
    f=frame(permit=True,zone='L1',cargo='top',towers={'A':'pair'})
    m.step(f,'RETRY')
    m.step(f,'PLACED')
    assert m.step(f,'RESTART').action=='HOLD'
    assert m.step(f).action=='HOLD'
    assert m.step(replace(f,retained=True)).action=='CAP'


def test_deadline_and_invalid_time():
    m=active()
    f=frame(cargo='empty',towers={'N':'theirs'},clear=OPEN)
    assert m.step(replace(f,t=166)).action=='OBSERVE'
    with pytest.raises(ValueError):
        m.step(f)
    with pytest.raises(ValueError):
        m.step(replace(f,t=float('nan')))
    assert m.step(replace(f,t=180)).action=='STOP'
    assert m.step(replace(f,t=181),'START').action=='STOP'


def test_no_stone_without_direct_transfer_or_confirmed_qualification():
    m=active()
    assert m.step(frame(stone_ready=True)).action!='RECEIVE'
    f=frame(towers={'A':'ours','N':'ours'},central='unknown',stone_ready=True)
    assert m.step(f).action=='OBSERVE'
    assert m.step(replace(f,cargo='shared')).action=='HOLD'
    assert m.step(replace(f,central='open',stone_ready=False)).action=='WAIT_STONE'


def test_shared_stone_does_not_finish_handoff():
    m=active()
    f=frame(towers={'A':'ours','S':'ours'},stone_ready=True)
    token=m.step(f).token
    assert m.step(replace(f,cargo='shared',detached=False),'ACK',token).action=='HOLD'
    assert m.pending.token==token
    assert m.step(replace(f,cargo='stone'),'ACK',token).action=='DELIVER'


def test_retroactive_and_repeated_qualification_forbidden():
    m=active()
    m.step(frame(towers={'A':'ours','A2':'ours'}))
    m.step(frame(towers={'A':'ours','N':'unknown'}))
    assert not m.qualified
    m.step(frame(towers={'N':'ours','S':'ours'}))
    evidence=m.qualification
    m.step(frame(towers={'N':'theirs','S':'theirs'}))
    assert m.qualified and m.qualification==evidence


def test_competing_options_and_time_limits():
    f=frame(towers={'A':'ours','S':'pair','N':'vacant'},clear=OPEN,supply=('pair','top'))
    assert active().step(f).target=='S'
    assert active().step(replace(f,towers={'A':'ours','N':'theirs','S':'vacant'})).action=='LIFT'
    assert active().step(replace(f,t=175.)).action=='OBSERVE'
    assert active().step(replace(f,cargo='pair')).target=='N'
    assert active(Budget(stone_enabled=False)).step(replace(f,towers={'N':'ours','S':'ours'},stone_ready=True)).action!='RECEIVE'


def test_original_site_restoration_must_match():
    for site,expected in [('N','HOLD'),('S','GET_TOP')]:
        m=active()
        m.step(frame(towers={'S':'theirs'},clear=OPEN))
        m.step(frame(cargo='lifted'),'FORCED')
        g=frame(permit=True,zone='L1',towers={'A':'pair'},supply=('top',),restored_site=site)
        m.step(g,'PLACED')
        assert m.step(replace(g,t=36),'RESTART').action==expected


def test_stone_must_be_removed_even_if_still_valid_at_retry():
    m=active()
    m.step(frame(towers={'A':'ours','N':'ours'}))
    f=frame(cargo='stone',permit=True,zone='L1')
    m.step(f,'RETRY')
    m.step(f,'PLACED')
    assert m.step(f,'RESTART').action=='HOLD'
    assert m.step(f).action=='HOLD'
    assert m.step(replace(f,cargo='empty')).action=='WAIT_STONE'


def test_endgame_time_boundaries():
    # Never choose an infeasible action. L1 flip takes 12s, take+cap 8s,
    # and both need a 3s margin, as in the M10 fixture.
    for seconds in range(0,31):
        for lead in (-60,20):
            for clear in ((),OPEN):
                f=replace(frame(towers={'A':'pair','N':'theirs'},supply=('top',),
                                threat=('N',),central='theirs',clear=clear,lead=lead),t=180-seconds)
                d=active().step(f)
                if not seconds:
                    assert d.action=='STOP'
                elif seconds<11:
                    assert d.action=='OBSERVE'
                elif seconds>=15 and lead==-60 and clear:
                    assert (d.action,d.target)==('LIFT','N')
                else:
                    assert (d.action,d.target)==('GET_TOP','A')
