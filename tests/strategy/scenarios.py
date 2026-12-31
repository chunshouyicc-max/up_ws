"""Deterministic input fixtures and independent expected outputs for M01–M12."""
from br_bringup.match import Frame


def step(t, expect, towers='', *, event='OBS', cargo='empty', supply=(), clear=(),
         central='open', q=False, phase='ACTIVE', **kwargs):
    # Each step is a new synchronized snapshot; omitted sites are not visible.
    states={'0':'vacant','1':'single','2':'pair','+':'ours','-':'theirs'}
    sites={item[:-1]:states[item[-1]] for item in towers.split()}
    options=dict(on_l1=not kwargs.get('on_l2',False),homed=True,safe=True,detached=True)
    options.update(kwargs)
    f=Frame(t,sites,cargo,supply,clear,central=central,**options)
    action,_,target=expect.partition(' ')
    return f,event,(action,target,q,phase)


START=step(0,'ENTER L1',event='START',permit=True,on_l1=False,phase='ENTERING')
ENTRY=step(10,'OBSERVE',event='DONE')
OPEN=('L1',)
BOTH=('pair','top')
m01=[
    START,
    step(10,'GET_PAIR A','A0 S0',event='DONE',supply=BOTH,clear=OPEN),
    step(13,'PLACE A','A0 S0',event='DONE',cargo='pair',clear=OPEN),
    step(24,'GET_TOP A','A2 S0',event='DONE',supply=BOTH,clear=OPEN),
    step(27,'CAP A','A2 S0',event='DONE',cargo='top',clear=OPEN),
    step(32,'GET_PAIR S','A+ S0',event='DONE',supply=BOTH,clear=OPEN),
    step(35,'PLACE S','A+ S0',event='DONE',cargo='pair',clear=OPEN),
    step(46,'GET_TOP S','A+ S2',event='DONE',supply=BOTH,clear=OPEN),
    step(49,'CAP S','A+ S2',event='DONE',cargo='top',clear=OPEN),
    step(54,'WAIT_STONE TRANSFER','A+ S+',event='DONE',q=True),
    step(60,'RECEIVE TRANSFER','A+ S+',stone_ready=True,q=True),
    step(67,'DELIVER CENTER',event='DONE',cargo='stone',q=True),
    step(85,'GET_PAIR A2','A20',event='DONE',central='ours',on_l2=True,
         supply=BOTH,q=True,lead=250),
    step(88,'PLACE A2','A20',event='DONE',cargo='pair',central='ours',q=True,lead=250),
    step(99,'GET_TOP A2','A22',event='DONE',supply=('top',),central='ours',q=True,lead=280),
    step(102,'CAP A2','A22',event='DONE',cargo='top',central='ours',q=True,lead=280),
    step(107,'OBSERVE','A2+',event='DONE',central='ours',q=True,lead=320),
    step(180,'STOP',event='WHISTLE',q=True,phase='END'),
]

m02=[START,ENTRY,
     step(39,'OBSERVE','A+ N1',supply=BOTH,clear=OPEN),
     step(44,'OBSERVE','A+ N2',supply=BOTH),
     step(46,'GET_TOP N','A+ N2',supply=BOTH,clear=OPEN),
     step(49,'CAP N','A+ N2',event='DONE',cargo='top',clear=OPEN),
     step(54,'WAIT_STONE TRANSFER','A+ N+',event='DONE',q=True)]

m03=[START,ENTRY,
     step(45,'OBSERVE','A+ N- S-'),
     step(47,'OBSERVE','A+ N- S-',blocked=('N',)),
     step(48,'LIFT N','A+ N-',clear=OPEN),
     step(52,'RETURN N','A+ N2',event='DONE',cargo='lifted',clear=OPEN),
     step(60,'WAIT_STONE TRANSFER','A+ N+',event='DONE',q=True)]

m04=[START,ENTRY,
     step(50,'GET_TOP N','A+ N2',supply=('top',),clear=OPEN),
     step(53,'CAP N','A+ N2',cargo='top',event='DONE',clear=OPEN),
     step(54,'STOP_REPLAN','A+ N-',cargo='top'),
     step(55,'HOLD','A+ N-',cargo='top',clear=OPEN),
     step(57,'CAP S','A+ N- S2',cargo='top',clear=OPEN),
     step(62,'WAIT_STONE TRANSFER','A+ N- S+',event='DONE',q=True)]

m06=[START,ENTRY,
     step(64,'WAIT_STONE TRANSFER','A+ S+',q=True),
     step(68,'RECEIVE TRANSFER','A+ S-',clear=OPEN,stone_ready=True,q=True),
     step(75,'DELIVER CENTER','A+ S-',cargo='stone',event='DONE',clear=OPEN,q=True),
     step(93,'LIFT S','A+ S-',event='DONE',central='ours',clear=OPEN,on_l2=True,q=True)]


def forced():
    # All three branches start with the SAME interrupted trip to N.
    # While the team handles the robot, gripper feedback is untrusted.
    return [START,ENTRY,
            step(46,'GET_TOP N','A+ N2',supply=('top',),clear=OPEN),
            step(49,'CAP N','A+ N2',cargo='top',event='DONE',clear=OPEN),
            step(50,'STOP',event='FORCED',cargo='top',phase='RETRY'),
            step(53,'LOCK',event='PLACED',cargo='unknown',zone='ground',permit=True,
                 on_l1=False,phase='RETRY'),
            step(56,'WAIT',event='PLACED',cargo='unknown',zone='L1',permit=True,phase='RESTART'),
            step(70,'WAIT',event='RESTART',cargo='unknown',zone='L1',permit=True,phase='RESTART'),
            step(71,'WAIT',zone='L1',cargo='unknown',phase='RESTART'),
            step(72,'WAIT',zone='L1',cargo='unknown',event='RESTART',phase='RESTART')]


def restart(expect,cargo,**options):
    return step(73,expect,'A+ N- S2',event='RESTART',zone='L1',permit=True,
                cargo=cargo,clear=OPEN,**options)


m09=[START,ENTRY,
     step(80,'RECEIVE TRANSFER','A+ N+',stone_ready=True,q=True),
     step(87,'DELIVER CENTER',cargo='stone',event='DONE',q=True),
     step(92,'REQUEST_RETRY L1',cargo='stone',central='theirs',q=True,phase='RETRY'),
     step(94,'WAIT',event='PLACED',zone='L1',permit=True,q=True,phase='RESTART'),
     step(96,'LIFT N','A+ N-',event='RESTART',zone='L1',permit=True,clear=OPEN,q=True)]


def endgame(lead,choice):
    return [START,ENTRY,
            step(165,choice,'A2 N- NW-',supply=('top',),central='theirs',
                 clear=('L1','NW'),threat=('N',),on_l2=True,lead=lead),
            step(179.9,'STOP',event='WHISTLE',phase='END'),
            step(180,'STOP',event='RESUME',permit=True,phase='END')]


m11=[START,ENTRY,
     step(88,'LIFT N','N-',central='theirs',clear=OPEN),
     step(92,'RETURN N','N2',cargo='lifted',event='DONE',central='theirs',clear=OPEN),
     step(100,'OBSERVE','N+',event='DONE',central='theirs'),
     step(111,'LIFT N','N-',central='theirs',clear=OPEN),
     step(115,'RETURN N','N2',cargo='lifted',event='DONE',central='theirs',clear=OPEN),
     step(123,'OBSERVE','N+',event='DONE',central='theirs'),
     step(136,'GET_TOP S','N- S2',supply=('top',),central='theirs',clear=OPEN),
     step(139,'CAP S','N- S2',cargo='top',event='DONE',central='theirs',clear=OPEN),
     step(144,'OBSERVE','S+',event='DONE',central='theirs')]

m12=[START,ENTRY,
     step(50,'LIFT N','N-',clear=OPEN),
     step(54,'RETURN N','N2',cargo='lifted',event='DONE',clear=OPEN),
     step(55,'STOP','N2',cargo='lifted',event='PAUSE',phase='PAUSED'),
     step(56,'LOCK','N2',cargo='lifted',event='RESUME',phase='PAUSED'),
     step(58,'RETURN N','N2 S2',cargo='lifted',event='RESUME',permit=True,clear=OPEN),
     step(59,'CONTINUE N','N2 S2',cargo='lifted',event='OLD:3',clear=OPEN),
     step(66,'OBSERVE','N+',event='DONE',clear=OPEN)]

SCENARIOS={
    'M01':('完整自建、接石、放石、继续得分至终场',{'全程':m01}),
    'M02':('敌方留下两层，等退出后借塔封顶',{'借塔':m02}),
    'M03':('敌方机构仍在上空，退出后原塔翻顶',{'禁入与翻顶':m03}),
    'M04':('我方持顶途中被抢封，保留载荷改投',{'改投':m04}),
    'M05':('防止错误取得保护资格',{
        '只有专属塔':[START,ENTRY,step(60,'OBSERVE','A+ A2+',stone_ready=True)],
        '公共塔先后成立':[START,ENTRY,step(50,'OBSERVE','N+ S2'),
                       step(60,'OBSERVE','N- S+',stone_ready=True)]}),
    'M06':('资格成立后被反翻，优先接石',{'已获资格':m06}),
    'M07':('强制重试仅回 L1，罚时结束不自启',{
        '空爪':forced()+[restart('HOME','empty',homed=False,home_clear=True),
                         step(76,'LIFT N','A+ N-',event='DONE',clear=OPEN)],
        '保留单顶':forced()+[restart('CAP S','top',retained=True)],
        '持物未知':forced()+[restart('HOLD','unknown')]}),
    'M08':('首次完全登台前故障',{
        '禁止回区':[START,step(3,'STOP',event='FAULT',on_l1=False,phase='REFEREE'),
                  step(7,'LOCK',event='PLACED',zone='L1',permit=True,phase='REFEREE')]}),
    'M09':('对手首放，我方持石失效',{'申请清石':m09}),
    'M10':('余时只够一项任务，哨响立即停',{
        '领先 20':endgame(20,'GET_TOP A'),'落后 60':endgame(-60,'LIFT N')}),
    'M11':('同塔反复被翻，转向另一座塔',{'两轮反翻':m11}),
    'M12':('翻顶中断和旧完成消息',{'原塔绑定':m12}),
}
