"""BR tactical simulation. Pure decisions, no ROS publishers or hardware access.

Times are monotonic seconds since the match signal. A frame contains only
current, verified observations. Missing tower IDs are unknown. A task token
identifies one action, never a permanent waypoint or an actuator command.
"""
from collections import Counter
from dataclasses import dataclass, field
import math

PRIVATE = ('A', 'A2')
PUBLIC = ('N', 'S')
UPPER = ('NW', 'NE', 'SW', 'SE')
SITES = PRIVATE + PUBLIC + UPPER


@dataclass(frozen=True)
class Frame:
    t: float
    towers: dict = field(default_factory=dict)  # vacant, single, pair, ours, theirs, unknown
    cargo: str = 'unknown'  # empty, pair, top, stone, lifted, shared, unknown
    supply: tuple = ()  # verified transferable pair/top; stone has its own handshake
    clear: tuple = ()   # L1 as a whole; named L2 sites separately
    blocked: tuple = ()  # unreachable paths or unsafe work envelope
    central: str = 'unknown'  # open, ours, theirs, unknown
    stone_ready: bool = False
    on_l1: bool = False  # complete L1 entry observed
    on_l2: bool = False  # entire robot on L2
    safe: bool = False   # safety and pose confirmed
    homed: bool = False
    home_clear: bool = False
    detached: bool = False
    permit: bool = False
    zone: str = ''
    lead: int = 0        # our estimated score minus theirs
    threat: tuple = ()   # observed risk of rapid counter-flip
    stale: bool = False
    restored_site: str = ''  # verified resolution of interrupted flip at restart
    l1_occupied: bool = False  # confirmed opponent in L1 public area
    opponent_pair: bool = False  # visible loaded departure from transfer
    upper_route: bool = False  # may PLAN an ascent; release still requires on_l2
    pickup_extra: float = 0.  # return from upper platform to transfer
    route_extra: dict = field(default_factory=dict)  # estimated approach time per site
    retained: bool = False  # ordinary cargo verified and legal to keep after retry


@dataclass(frozen=True)
class Budget:
    """Illustrative simulation assumptions, including travel and withdrawal."""
    reserve: float = 3
    home: float = 3
    pickup: float = 3
    pair: float = 11
    cap: float = 5
    flip: float = 12
    upper_extra: float = 11
    receive: float = 7
    deliver: float = 18
    flip_enabled: bool = True
    stone_enabled: bool = True
    upper_enabled: bool = True

    def __post_init__(self):
        if any(not math.isfinite(x) or x < 0 for x in
               (self.reserve, self.home, self.pickup, self.pair, self.cap, self.flip,
                self.upper_extra, self.receive, self.deliver)):
            raise ValueError('invalid duration')


@dataclass(frozen=True)
class Decision:
    action: str
    target: str
    why: str
    token: int = 0  # 0 = no new task


@dataclass(frozen=True)
class Option:
    kind: str
    site: str
    cost: float
    swing: int
    expected: float


class BaselineMatch:
    def __init__(self, budget=Budget()):
        self.budget = budget
        self.phase = 'READY'
        self.last_t = -1.
        self.visited = self.qualified = False
        self.first_stone = ''
        self.qualification = None
        self.earliest = None
        self.forced = False
        self.origin = ''
        self.check_retained = False
        self.flips = Counter()
        self.sequence = 0
        self.pending = None
        self.completed = []
        self.note = ''

    def reply(self, action, why, target=''):
        return Decision(action, target, self.note + why)

    def issue(self, action, why, target=''):
        self.sequence += 1
        self.pending = Decision(action, target, self.note + why, self.sequence)
        return self.pending

    def stop(self, phase, why):
        self.pending = None
        self.phase = phase
        return self.reply('STOP', why)

    def observe(self, f):
        if f.central in ('ours', 'theirs') and not self.first_stone:
            self.first_stone = f.central
        if not self.qualified:
            ours = [s for s in SITES if f.towers.get(s) == 'ours']
            if len(ours) >= 2 and any(s not in PRIVATE for s in ours):
                self.qualification = (f.t, tuple(ours))
                self.qualified = True
                self.note += '同帧有效全塔 ' + '+'.join(ours) + '，本场资格锁存。'

    def allowed(self, f, site):
        if site not in SITES or site in f.blocked:
            return False
        if site in PRIVATE:
            return True
        if site in PUBLIC:
            return 'L1' in f.clear
        return self.budget.upper_enabled and site in f.clear and (f.on_l2 or f.upper_route)

    def confirmed(self, f, task):
        stage = f.towers.get(task.target)
        kind = task.action
        if kind == 'ENTER':
            return f.on_l1 and f.cargo == 'empty'
        if kind == 'HOME':
            return f.homed and f.cargo == 'empty'
        if kind in ('GET_PAIR', 'GET_TOP', 'RECEIVE'):
            return f.detached and f.cargo == {
                'GET_PAIR': 'pair', 'GET_TOP': 'top', 'RECEIVE': 'stone'}[kind]
        if kind == 'LIFT':
            return (f.cargo == 'lifted' and stage == 'pair'
                    and (task.target not in UPPER or f.on_l2))
        if kind == 'DELIVER':
            return f.on_l2 and f.central == 'ours' and f.cargo == 'empty' and f.detached
        return (kind in ('PLACE', 'CAP', 'RETURN') and f.cargo == 'empty' and f.detached
                and stage == ('pair' if kind == 'PLACE' else 'ours')
                and (task.target not in UPPER or f.on_l2))

    def valid_pending(self, f, task):
        kind, site = task.action, task.target
        if kind == 'HOME':
            return f.home_clear and f.cargo == 'empty'
        if kind == 'ENTER':
            return f.cargo == 'empty'
        if kind in ('RECEIVE','DELIVER'):
            return (not self.first_stone and f.central == 'open' and
                    (f.cargo == 'stone' if kind == 'DELIVER' else
                     (f.cargo == 'empty' and f.stone_ready)))
        if not self.allowed(f,site):
            return False
        stage = f.towers.get(site)
        if kind == 'RETURN':
            return site == self.origin and f.cargo == 'lifted' and stage == 'pair'
        if kind == 'LIFT':
            return stage == 'theirs' and f.cargo == 'empty'
        cargo = 'pair' if kind in ('GET_PAIR','PLACE') else 'top'
        if stage != ('vacant' if cargo == 'pair' else 'pair'):
            return False
        if kind.startswith('GET_'):
            return f.cargo == 'empty' and cargo in f.supply
        return f.cargo == cargo

    def step(self, f, event='OBS', ack=0):
        """Consume one synchronized snapshot and at most one external event."""
        if not math.isfinite(f.t) or f.t < 0 or f.t < self.last_t:
            raise ValueError('match time must be finite and nondecreasing')
        self.last_t, self.note = f.t, ''
        if self.phase == 'END' or f.t >= 180 or event == 'WHISTLE':
            return self.stop('END','终场，停止所有动作')
        # A pause may arrive after physical pickup but before its ACK.
        # Reserve the original site even if the input is interrupted.
        if self.pending and self.pending.action == 'LIFT' and f.cargo == 'lifted':
            self.origin = self.pending.target
        if event == 'DANGER':
            return self.stop('REFEREE','危险停机，等待现场处置')
        if self.phase == 'REFEREE':
            return self.reply('LOCK','裁判处置中，无自动恢复路径')
        if self.phase == 'READY':
            if event != 'START' or not f.permit or not f.safe or f.stale or not f.homed or f.cargo!='empty':
                return self.reply('WAIT','等待许可、空爪和启动自检')
            self.phase = 'ENTERING'
            return self.issue('ENTER','空载登台，等待整车完全进入','L1')
        if event in ('FAULT','FORCED','RETRY'):
            if not self.visited:
                return self.stop('REFEREE','尚未完全进入 L1，无合法的本队回区分支')
            self.forced |= event == 'FORCED'
            self.earliest = None
            return self.stop('RETRY','停止作动，等待允许搬回己方 L1')
        if self.phase == 'RETRY':
            if event == 'PLACED' and f.permit and f.zone == 'L1':
                self.phase = 'RESTART'
                self.earliest = f.t + (15 if self.forced else 0)
                return self.reply('WAIT',f'回区确认，最早第 {self.earliest:g} 秒可获准重启')
            return self.reply('LOCK','等待裁判许可和己方 L1 回区确认')
        if self.phase == 'RESTART':
            if f.t < self.earliest:
                return self.reply('WAIT',f'仍需等待 {self.earliest-f.t:g} 秒，禁止回零')
            if event!='RESTART' or not f.permit or f.zone!='L1' or not f.on_l1 or not f.safe or f.stale:
                return self.reply('WAIT','到时不自启，等待许可、启动开关及 L1 验位')
            self.phase, self.forced = 'ACTIVE', False
            self.check_retained = True
            if self.origin and f.cargo=='empty' and f.restored_site==self.origin:
                self.origin = ''
            self.note = '已获准重启，按新观测重选。'
        elif event == 'PAUSE' or not f.safe or f.stale:
            return self.stop('PAUSED','暂停或观测失效，撤销旧任务，保留承托')
        elif self.phase == 'PAUSED':
            if event!='RESUME' or not f.permit:
                return self.reply('LOCK','等待明确恢复许可')
            self.phase = 'ACTIVE' if self.visited else 'ENTERING'
            self.note = '复核后恢复。'

        if self.phase == 'ACTIVE':
            self.observe(f)
        if self.check_retained:
            if f.cargo=='stone':
                return self.reply('HOLD','重试持石须按裁判要求清理，未确认清空')
            if f.cargo in ('pair','top') and not f.retained:
                return self.reply('HOLD','未确认所持物在重试后仍合法，禁止继续放置')
            if f.cargo in ('empty','pair','top'):
                self.check_retained = False
        if self.pending and self.pending.action not in ('HOME', 'RETURN') and not f.homed:
            return self.stop('PAUSED','机构状态丢失，暂停并保留载荷')
        if f.cargo=='stone' and self.first_stone:
            self.pending = None
            self.phase = 'RETRY'
            self.earliest = None
            return self.reply('REQUEST_RETRY','首放已定，持石失效，申请重试清理','L1')
        if f.cargo=='shared' and self.pending and self.pending.action=='RECEIVE':
            return self.reply('HOLD','仍在共同承托，不能退车，继续等待独立夹持确认')
        if f.cargo not in ('empty','top','pair','stone','lifted'):
            self.pending = None
            return self.reply('HOLD','持物不明或双方共同承托，保持并核实')
        if event=='ACK' and (not self.pending or ack != self.pending.token):
            self.note += '忽略旧回执。'
            if not self.pending:
                return self.reply('HOLD','没有对应任务，等待新观测')
        elif event=='ACK':
            task = self.pending
            if not self.confirmed(f,task):
                self.pending = None
                return self.stop('PAUSED','回执与实物不符，暂停复核')
            self.completed.append(task)
            self.pending = None
            self.note += f'确认 {task.action} {task.target}。'
            if task.action=='ENTER':
                self.visited, self.phase = True,'ACTIVE'
                self.observe(f)
            elif task.action=='LIFT':
                self.origin = task.target
            elif task.action=='RETURN':
                self.flips[task.target] += 1
                self.origin = ''
        if self.pending:
            if not self.valid_pending(f,self.pending):
                self.pending = None
                return self.reply('STOP_REPLAN','当前目标或持物已变，停止旧任务，等待安全改选')
            return self.reply('CONTINUE',f'保持任务 #{self.pending.token}，不重复下发',self.pending.target)
        if self.phase=='ENTERING':
            if f.cargo!='empty':
                return self.reply('HOLD','未完成空载登台')
            return self.issue('ENTER','继续确认首次完整登台','L1')
        return self.choose(f)

    def choose(self,f):
        b=self.budget
        left=180-f.t-b.reserve
        if self.origin or f.cargo=='lifted':
            if (self.origin and f.cargo=='lifted' and self.allowed(f,self.origin)
                    and f.towers.get(self.origin)=='pair'):
                return self.issue('RETURN','抬起后只允许翻回同一座塔',self.origin)
            return self.reply('HOLD','原塔绑定未解除，等待原塔和夹具复核',self.origin)
        if not f.homed:
            if f.cargo=='empty' and f.home_clear and left>=b.home:
                return self.issue('HOME','空爪且回零空间已确认，底盘保持停止')
            return self.reply('HOLD','机构未就绪，禁止带物或盲目回零')
        if f.cargo=='stone':
            if not (self.qualified and f.central=='open' and b.stone_enabled and b.deliver<=left):
                return self.reply('HOLD','持石，中央状态、资格、能力或时间不足')
            return self.issue('DELIVER','仅送中央，需登台并确认稳定脱离','CENTER')
        stone_possible = (b.stone_enabled and not self.first_stone
                          and b.receive+b.deliver<=left)
        if self.qualified and stone_possible and f.cargo=='empty':
            if f.central!='open':
                return self.reply('OBSERVE','首放未明确，保留接石能力')
            if f.stone_ready:
                return self.issue('RECEIVE','资格永久有效，直接接石，不回头追塔','TRANSFER')
            return self.reply('WAIT_STONE','回接石位，等待合法直接交接','TRANSFER')

        options=[]
        for site in SITES:
            if not self.allowed(f,site):
                continue
            stage=f.towers.get(site)
            factor=2 if site in UPPER else 1
            extra=b.upper_extra if site in UPPER else 0
            if stage in ('vacant','pair'):
                need='pair' if stage=='vacant' else 'top'
                if f.cargo!=need and not (f.cargo=='empty' and need in f.supply):
                    continue
                kind='PLACE' if need=='pair' else 'CAP'
                cost=(b.pair if need=='pair' else b.cap)+extra
                if f.cargo=='empty':
                    cost+=b.pickup
                swing=(30 if need=='pair' else 40)*factor
                expected=.95*swing
            elif stage=='theirs' and site not in PRIVATE and f.cargo=='empty' and b.flip_enabled:
                kind='LIFT'
                cost=b.flip+extra
                swing=80*factor
                expected=.85*swing*(.35 if site in f.threat else 1.)/(1+self.flips[site])
            else:
                continue
            cost=self.travel_cost(f,kind,site,cost)
            if cost<=left:
                options.append(Option(kind,site,cost,swing,expected))
        if not options:
            if f.cargo!='empty':
                return self.reply('HOLD','保持载荷，未发现合法且来得及的兼容目标')
            if 'L1' not in f.clear and any(s in f.towers for s in PUBLIC):
                return self.reply('OBSERVE','L1 公共区优先权未释放或不明，不进入')
            if any(f.towers.get(s)=='single' for s in SITES):
                return self.reply('OBSERVE','单层塔无法用双大地补层，等待其它机会')
            if not self.qualified and any(f.towers.get(s)=='ours' for s in SITES):
                return self.reply('OBSERVE','缺少两座同时有效且含公共塔的证据，不能接石')
            return self.reply('OBSERVE','无可完成的合法任务，等待新观测或供料')
        ours=[s for s in SITES if f.towers.get(s)=='ours']
        def remaining(o):
            total=o.cost
            if o.kind=='PLACE':
                total+=b.pickup+b.cap+(b.upper_extra if o.site in UPPER else 0)
            if not ours or (o.site in PRIVATE and not any(s not in PRIVATE for s in ours)):
                total+=2*b.pickup+b.pair+b.cap
            return total+b.receive+b.deliver
        race=[o for o in options if remaining(o)<=left] if stone_possible and not self.qualified else []
        winner = self.select(f, options, race, remaining)
        if isinstance(winner,Decision):
            return winner
        if winner is not None:
            why = f'按对抗策略选择 {winner.site}，预计 {winner.cost:g} 秒'
        elif race:
            # Prefer one stable private tower. Existing public towers can
            # replace one or both pickup trips to build a public tower.
            def rank(o):
                redundant=bool(ours) and all(s in PRIVATE for s in ours) and o.site in PRIVATE
                return (redundant, not ours and o.site not in PRIVATE,remaining(o),-o.expected)
            winner=min(race,key=rank)
            why=f'争资格，预计含后续争石 {remaining(winner):g} 秒'
        else:
            # A feasible comeback takes priority when an otherwise reliable
            # smaller gain would still leave us behind.
            def value(o):
                return (f.lead<0 and o.swing+f.lead>0,o.expected,-o.cost)
            winner=max(options,key=value)
            why=(f'收官，分差 {f.lead:+d}，可用 {left:g} 秒，预计耗时 {winner.cost:g} 秒，'
                 f'可改变分差 {winner.swing}，折算 {winner.expected:.1f}')
        if len(options)>1:
            why += '。候选 ' + '、'.join(
                f'{o.site} {o.kind} {o.cost:g}秒/折算{o.expected:.1f}' for o in options)
        if winner.kind=='LIFT':
            why+=f'。本场已翻此塔 {self.flips[winner.site]} 次'
        action=winner.kind
        if f.cargo=='empty':
            action={'PLACE':'GET_PAIR','CAP':'GET_TOP'}.get(action,action)
        return self.issue(action,why,winner.site)

    def travel_cost(self, f, kind, site, cost):
        return cost

    def select(self, f, options, race, remaining):
        """Optional tactical ranking after common legality and payload checks."""
        return None


class Match(BaselineMatch):
    """Use the observed route and counter-flip threat. Never access the rival's plan."""

    wait_pair = True
    wait_clear = True

    def __init__(self,budget=Budget()):
        super().__init__(budget)
        self.wait_started = None

    def travel_cost(self, f, kind, site, cost):
        if f.cargo=='empty' and kind!='LIFT':
            cost+=f.pickup_extra
        elif f.on_l2 and site in UPPER and f.upper_route:
            cost-=self.budget.upper_extra
        return cost+f.route_extra.get(site,0.)

    def select(self, f, options, race, remaining):
        own = [s for s in SITES if f.towers.get(s)=='ours']
        if race:
            # Wait outside a contested site only with a private tower secured.
            # No future target or opponent task ID is available to the policy.
            if (f.cargo=='empty' and any(s in PRIVATE for s in own)
                    and all(o.site in PRIVATE or o.kind=='PLACE' for o in race)):
                limit = (4 if self.wait_clear and f.l1_occupied else
                         12 if self.wait_pair and f.opponent_pair else 0)
                if limit and 180-f.t >= min(map(remaining,race))+limit+self.budget.reserve:
                    if self.wait_started is None:
                        self.wait_started=f.t
                    if f.t-self.wait_started < limit:
                        return self.reply('OBSERVE','保持空爪，在区外等短暂交接或翻顶机会')
            self.wait_started = None
            def rank(o):
                redundant = own and all(s in PRIVATE for s in own) and o.site in PRIVATE
                # Prefer an immediately completable public tower over two trips.
                risk = 6 if o.site in f.threat else 0
                return (bool(redundant), remaining(o)+risk,
                        o.site not in PRIVATE, -o.expected)
            return min(race,key=rank)
        def value(o):
            # In the last seconds favor a winning swing, otherwise compare
            # achievable score rate, discounting exposed lower blocks.
            gain=o.expected
            if o.kind=='PLACE' and o.site not in PRIVATE:
                gain *= .72
            return (f.lead<0 and f.lead+o.swing>0, gain/max(.1,o.cost),gain)
        return max(options,key=value)
