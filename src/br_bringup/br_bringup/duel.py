"""Two independent Match instances, simultaneous observations, discrete-event arena."""
from dataclasses import dataclass,field
from collections import Counter
from random import Random
from math import ceil
from .match import BaselineMatch, Frame, PRIVATE, PUBLIC, UPPER, SITES

RIVALS=('balanced','builder','raider','high','rush')


class Rival(BaselineMatch):
    def __init__(self,style,budget):
        super().__init__(budget)
        if style not in RIVALS:
            raise ValueError(style)
        self.style=style

    def select(self,f,options,race,remaining):
        if self.style=='balanced':
            return None
        candidates=race or options
        own=any(f.towers.get(s)=='ours' for s in PRIVATE)
        def score(o):
            public=o.site not in PRIVATE
            extra=f.route_extra.get(o.site,0)
            if self.style=='builder':
                return (not (own and race and not public),o.kind!='LIFT',not public,
                        o.kind=='CAP',-o.cost-extra)
            if self.style=='raider':
                return (o.kind=='LIFT',public and o.kind=='CAP',not public,-o.cost-extra,o.swing)
            if self.style=='high':
                return (not own and bool(race) and not public,o.site in UPPER,o.swing,-extra)
            if race:
                return (-remaining(o)-extra,public,-o.cost)
            return (o.swing/(o.cost+extra),o.swing)
        return max(candidates,key=score)


@dataclass
class Tower:
    lower: int = -1
    top: int = -1
    lifted: bool = False
    changes: int = 0

    def view(self,side):
        if self.lower<0:
            return 'vacant'
        if self.top<0 or self.lifted:
            return 'pair'
        return 'ours' if self.top==side else 'theirs'


@dataclass
class Bot:
    brain: BaselineMatch
    speed: float
    cargo: str='empty'
    position: str='start'
    inventory: set=field(default_factory=set)
    supply: tuple=()    # (due, cargo)
    job: tuple=()       # (due, stage, task)
    event: str='START'
    ack: int=0
    stats: Counter=field(default_factory=Counter)
    qualified_at: int=-1
    placed_at: float=-1
    counts: Counter=field(default_factory=Counter)


def site(side,s):
    return f'{side}:{s}' if s in PRIVATE else s


def zone(s):
    return 'L1' if s in PUBLIC else s if s in UPPER else ''


class Arena:
    """No motor or ROS I/O. Each side sees only field observations and its own load."""
    def __init__(self,seed,brains,trace=False,pace=1.,fault=.035):
        if len(brains)!=2 or brains[0] is brains[1] or any(b.phase!='READY' for b in brains):
            raise ValueError('need two fresh independent policies')
        if not .5<=pace<=2 or not 0<=fault<=1:
            raise ValueError('invalid simulation parameters')
        self.seed=seed
        self.pace=pace
        self.fault=fault
        self.towers={site(i,s):Tower() for i in range(2) for s in SITES}
        self.bots=[Bot(brain,self.rand(i,'speed').uniform(.91,1.09)) for i,brain in enumerate(brains)]
        self.locks={}
        self.stone=-1
        self.stone_time=None
        self.tops=12
        self.trace=[] if trace else None
        self.tick=0
        self.history=[]
        self.frames=[]
        self.refill=0

    def rand(self,i,*key):
        # Common random draws per side, action type and occurrence. Decisions
        # that consume different numbers of draws cannot shift the other side.
        return Random(str((self.seed,i,*key)))

    def log(self,i,event,detail=''):
        if self.trace is not None:
            self.trace.append(dict(t=self.tick,side=i,event=event,detail=detail,
                                   cargo=self.bots[i].cargo,score=self.score(),stone=self.stone))

    def breakdown(self):
        points=[Counter(tr=b.stats['tr']) for b in self.bots]
        for key,t in self.towers.items():
            mul=2 if key in UPPER else 1
            if t.lower>=0:
                points[t.lower]['lower']+=30*mul
                points[t.lower]['upper_count']+=2 if mul==2 else 0
                points[t.lower]['lower_count']+=2 if mul==1 else 0
            if t.top>=0 and not t.lifted:
                p=points[t.top]
                p['tops']+=40*mul
                p['colors']+=1
                p['upper_count' if mul==2 else 'lower_count']+=1
        if self.stone>=0:
            points[self.stone]['stone']=250
        return points

    def score(self):
        return [sum(p[k] for k in ('tr','lower','tops','stone')) for p in self.breakdown()]

    def winner(self):
        a,b=self.breakdown()
        for label,x,y in [('points',*self.score())]+[(k,a[k],b[k]) for k in
                                      ('stone','colors','upper_count','lower_count')]:
            if x!=y:
                return int(x<y),label
        return -1,'draw'

    def supply_step(self,i):
        b=self.bots[i]
        if b.supply and b.supply[0]<=self.tick:
            if b.supply[1]=='stone' and self.tick<self.refill:
                return
            _,item=b.supply
            b.supply=()
            if item=='stone':
                if self.stone<0:
                    b.inventory.add('stone')
                    self.refill=self.tick+2
                    self.log(i,'TR','stone')
            elif item=='pair' or self.tops>0:
                if item=='top':
                    self.tops-=1
                b.inventory.add(item)
                b.stats['tr']+=10 if item=='pair' else 5
                self.log(i,'TR',item)
        if b.supply:
            return
        if b.brain.qualified and self.stone<0 and b.cargo!='stone' and 'stone' not in b.inventory:
            item='stone'
        elif 'pair' not in b.inventory and b.stats['pairs_supplied']<10:
            item='pair'
            b.stats['pairs_supplied']+=1
        elif 'top' not in b.inventory and self.tops>0:
            item='top'
        else:
            return
        b.counts['tr_'+item]+=1
        delay=self.rand(i,'tr',item,b.counts['tr_'+item]).uniform(6,11)
        b.supply=(self.tick+ceil(delay*self.pace),item)

    def frame(self,i,points):
        b=self.bots[i]
        other=self.bots[1-i]
        clear=tuple(z for z in ('L1',)+UPPER if self.locks.get(z,i)==i)
        towers={s:self.towers[site(i,s)].view(i) for s in SITES}
        near=other.position
        threat=tuple(s for s in PUBLIC+UPPER if near==s or self.towers[s].changes>=2)
        return Frame(t=self.tick,towers=towers,cargo=b.cargo,supply=tuple(sorted(b.inventory)),
                     clear=clear,central='open' if self.stone<0 else 'ours' if self.stone==i else 'theirs',
                     stone_ready='stone' in b.inventory and self.stone<0,
                     on_l1=b.position not in UPPER+('start','CENTER'),
                     on_l2=b.position in UPPER+('CENTER',),upper_route=True,
                     safe=True,homed=True,detached=True,permit=b.event in ('START','PLACED','RESTART'),
                     zone='L1' if b.position=='retry' else '',lead=points[i]-points[1-i],
                     l1_occupied=self.locks.get('L1')==1-i,
                     opponent_pair=near=='TRANSFER' and other.cargo=='pair',
                     threat=threat,retained=True,pickup_extra=7 if b.position in UPPER+('CENTER',) else 0,
                     route_extra={s:self.extra(i,s) for s in SITES})

    def extra(self,i,s):
        # Cost model in seconds. Both teams approach their own side of L2.
        near=('NW','SW') if i==0 else ('NE','SE')
        if s in UPPER:
            return 0 if s in near else 3
        if s=='N' or s=='A2':
            return 3
        return 0

    def release(self,i):
        self.locks={z:v for z,v in self.locks.items() if v!=i}

    def start_job(self,i,d):
        b=self.bots[i]
        b.counts[d.action]+=1
        rng=self.rand(i,d.action,b.counts[d.action])
        scale=b.speed*rng.uniform(.87,1.13)*self.pace
        timing={'ENTER':9,'GET_PAIR':3,'GET_TOP':3,'PLACE':11,'CAP':5,'LIFT':8,
                'RETURN':4,'RECEIVE':7,'DELIVER':18}
        duration=timing[d.action]
        contact=d.action in ('PLACE','CAP','LIFT')
        if contact:
            duration+=self.extra(i,d.target)
            if d.target in UPPER and b.position not in UPPER+('CENTER',):
                duration+=10
        if d.action in ('GET_PAIR','GET_TOP','RECEIVE') and b.position in UPPER+('CENTER',):
            duration+=7
        finish=self.tick+max(1.1,duration*scale)
        if contact:
            # Entry into shared workspace is ordered by continuous arrival time.
            b.job=(finish-2*scale,'arrive',(d,finish))
        else:
            b.job=(finish,'finish',d)
        self.log(i,d.action,d.target+' '+d.why)

    def retry(self,i,forced):
        b=self.bots[i]
        self.release(i)
        if forced:
            b.brain.step(self.frame(i,self.score()),'FORCED')
        b.stats['forced' if forced else 'cleanup']+=1
        b.job=(self.tick+6,'placed',None)
        self.log(i,'FORCED' if forced else 'CLEANUP')

    def resolve(self,i):
        b=self.bots[i]
        due,stage,task=b.job
        b.job=()
        if stage=='placed':
            assert b.brain.visited
            if b.cargo=='stone':
                b.cargo='empty'
            b.position='retry'
            b.event='PLACED'
            self.log(i,'PLACED','L1')
            return
        if stage=='restart':
            b.event='RESTART'
            self.log(i,'RESTART','L1')
            return
        if stage=='arrive':
            d,finish=task
            z=zone(d.target)
            if not b.brain.valid_pending(self.frame(i,self.score()),d):
                b.stats['conflict']+=1
                self.log(i,'YIELD',d.target)
                cancelled=b.brain.step(self.frame(i,self.score()))
                assert cancelled.action=='STOP_REPLAN'
                return
            if z:
                assert self.locks.get(z,i)==i
                self.locks[z]=i
            b.position=d.target
            b.job=(finish,'finish',d)
            return
        d=task
        k,s=d.action,d.target
        assert d==b.brain.pending
        if k in ('PLACE','CAP','LIFT','RETURN'):
            assert not zone(s) or self.locks[zone(s)]==i
            assert b.position==s
        if k in ('PLACE','CAP','LIFT','DELIVER') and self.rand(i,'fault',k,b.counts[k]).random()<self.fault:
            # Simulated infraction before release. The stone must be removed.
            self.retry(i,True)
            return
        if k=='ENTER':
            b.position='entry'
        elif k in ('GET_PAIR','GET_TOP','RECEIVE'):
            b.position='TRANSFER'
            item={'GET_PAIR':'pair','GET_TOP':'top','RECEIVE':'stone'}[k]
            if item=='stone' and self.stone>=0:
                cancelled=b.brain.step(self.frame(i,self.score()))
                assert cancelled.action=='STOP_REPLAN'
                return
            assert b.cargo=='empty' and item in b.inventory
            assert item!='stone' or b.brain.qualified
            b.inventory.remove(item)
            b.cargo=item
        elif k=='DELIVER':
            assert b.brain.qualified and b.cargo=='stone'
            if self.stone>=0:
                return  # the next observation will request removal
            self.stone=i
            self.stone_time=self.tick
            b.cargo='empty'
            b.position='CENTER'
        else:
            tower=self.towers[site(i,s)]
            if k=='PLACE':
                assert b.cargo=='pair' and tower.lower<0
                tower.lower=i
                b.stats['placed']+=1
                b.cargo='empty'
            elif k=='CAP':
                assert b.cargo=='top' and tower.lower>=0 and tower.top<0
                tower.top=i
                b.cargo='empty'
                b.stats['capped']+=1
            elif k=='LIFT':
                assert b.cargo=='empty' and tower.top==1-i and not tower.lifted
                tower.lifted=True
                b.cargo='lifted'
            elif k=='RETURN':
                assert b.cargo=='lifted' and b.brain.origin==s and tower.lifted
                tower.top=i
                tower.changes+=1
                tower.lifted=False
                b.cargo='empty'
                b.stats['flipped']+=1
            else:
                raise ValueError(k)
            if k!='LIFT':
                self.release(i)
        b.event,b.ack='ACK',d.token
        self.log(i,'DONE',k+' '+s)

    def play(self):
        for self.tick in range(180):
            # Resolve all previously scheduled effects before either policy reads.
            while True:
                ready=[(b.job[0],i) for i,b in enumerate(self.bots) if b.job and b.job[0]<=self.tick]
                if not ready:
                    break
                self.resolve(min(ready)[1])
            order=(self.seed%2,1-self.seed%2)
            for i in order:
                self.supply_step(i)
            points=self.score()
            snapshots=[self.frame(i,points) for i in range(2)]
            for i,b in enumerate(self.bots):
                f=snapshots[i]
                if b.brain.phase=='ACTIVE':
                    b.brain.observe(f)
                if b.brain.qualified and b.qualified_at<0:
                    b.qualified_at=self.tick
                    self.log(i,'QUALIFIED')
                if b.job:
                    if b.cargo=='stone' and self.stone>=0 and b.brain.phase=='ACTIVE':
                        b.job=()
                    else:
                        continue
                event=b.event
                d=b.brain.step(f,event,b.ack)
                b.event,b.ack='OBS',0
                if d.token:
                    self.start_job(i,d)
                elif d.action=='REQUEST_RETRY':
                    self.retry(i,False)
                elif event=='PLACED':
                    b.job=(max(self.tick+1,b.brain.earliest),'restart',None)
                elif d.action in ('HOLD','WAIT_STONE','OBSERVE'):
                    b.stats[d.action]+=1
                elif d.action in ('STOP','LOCK'):
                    raise AssertionError((self.tick,i,d))
            if self.trace is not None:
                self.history.append(points)
                self.frames.append(dict(t=self.tick,locks=self.locks.copy(),stone=self.stone,
                    towers={k:[v.lower,v.top,v.lifted] for k,v in self.towers.items()},
                    bots=[dict(position=b.position,cargo=b.cargo,phase=b.brain.phase,
                               inventory=sorted(b.inventory),qualified=b.brain.qualified,
                               action=b.brain.pending.action if b.brain.pending else 'WAIT',
                               target=b.brain.pending.target if b.brain.pending else '') for b in self.bots]))
        # A completion at 179.8 s counts, one exactly on the whistle does not.
        while True:
            ready=[(b.job[0],i) for i,b in enumerate(self.bots) if b.job and b.job[0]<180]
            if not ready:
                break
            self.tick,side=min(ready)
            self.resolve(side)
        self.tick=180
        for i,b in enumerate(self.bots):
            if b.job:
                b.stats['unfinished']=1
            b.brain.step(self.frame(i,self.score()),'WHISTLE')
            self.log(i,'END')
        # Material conservation at the whistle includes genuinely held pieces.
        assert self.tops + sum('top' in b.inventory for b in self.bots) + sum(
            b.cargo=='top' for b in self.bots) + sum(t.top>=0 for t in self.towers.values()) == 12
        for i,b in enumerate(self.bots):
            pairs=sum(t.lower==i for t in self.towers.values())+(b.cargo=='pair')+('pair' in b.inventory)
            assert pairs<=10 and b.stats['tr']==10*pairs+5*(b.stats['capped']+
                (b.cargo=='top')+('top' in b.inventory))
        return self
