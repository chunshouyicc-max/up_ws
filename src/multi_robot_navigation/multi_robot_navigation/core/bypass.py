"""One outstanding grid job. A detour never completes a scheduler segment."""
from concurrent.futures import ThreadPoolExecutor
from dataclasses import dataclass
import math

from .local_grid import RollingGrid
from .omni import OmniLOS, rotate, wrap


@dataclass
class Decision:
    grid: RollingGrid
    state: str
    path: list


def decide(arena, pose, target, obstacles, support, active=()):
    g = RollingGrid(arena,pose,obstacles,support)
    if active and all(g.line(a,b,tracking=True) for a,b in zip([pose,*active],active)):
        return Decision(g,'KEEP',list(active))
    end = active[-1] if active else g.clipped(target)
    if not active and g.line(pose, end, direct=True):
        return Decision(g,'DIRECT',[])
    # The original segment is commissioned. A margin overlap at the start
    # can only be exited through P0's low-speed, strictly separating check.
    if not active and not g.direct[g.half,g.half]:
        return Decision(g,'MARGIN',[])
    path = g.plan(end)
    if not path:
        return Decision(g,'BLOCKED',[])
    return Decision(g,'BYPASS',path)


class LocalPilot:
    def __init__(self, arena):
        self.arena = arena
        self.worker = ThreadPoolExecutor(max_workers=1,thread_name_prefix='br-local')
        self.job = None
        self.reset()

    def reset(self):
        if self.job is not None:
            self.job.cancel()
        self.job = self.detour = self.latest = None
        self.last_submit = self.last_ready = -math.inf
        self.context = None
        self.hold_since = None
        self.revisions = 0
        self.clear_scans = 3
        self.last_clear_stamp = -1
        self.state = 'INITIAL'

    def close(self):
        self.reset()
        self.worker.shutdown(wait=True,cancel_futures=True)

    def active(self, main):
        return self.detour or main

    def refresh(self, main, pose, xy, support, now, publish, stamp):
        context = (main.index,self.revisions)
        if self.job and self.job.done():
            decision = self.job.result()
            self.job = None
            start = decision.grid.pose
            if (self.context == context and now-self.last_submit < .30 and
                    math.dist(pose[:2],start[:2]) < .18 and abs(wrap(pose[3]-start[3])) < .18):
                self.last_ready = self.last_submit
                self.install(main,pose,decision)
                self._confirm(decision.state, self.submitted_scan)
                publish(decision)
        if self.job is None and now-self.last_submit >= .095:
            self.last_submit = now
            self.submitted_scan = stamp
            self.context = (main.index,self.revisions)
            active = self.detour.points[self.detour.index:] if self.detour else ()
            self.job = self.worker.submit(decide,self.arena,pose,main.points[main.index],
                                          xy,support,active)
        if now-self.last_ready > .35:
            return 'STALE_GRID'
        if self.state != 'BLOCKED' and self.clear_scans < 3:
            return 'CHECK_CLEAR'
        return self.state

    def _confirm(self, state, stamp):
        if state == 'BLOCKED':
            self.clear_scans = 0
            self.last_clear_stamp = stamp
        elif state == 'BYPASS':
            # A new, independent safe path was found, not a disappearance of hits.
            self.clear_scans = 3
        elif stamp > self.last_clear_stamp:
            self.clear_scans = min(3,self.clear_scans+1)
            self.last_clear_stamp = stamp

    def install(self, main, pose, result):
        self.latest = result.grid
        self.state = result.state
        if result.state == 'BYPASS':
            # Keep heading through the bypass. The original controller still
            # owns the final target yaw, tool compensation and completion token.
            points = [(p[0],p[1],pose[2],pose[3]) for p in result.path]
            cfg = dict(main.cfg, vx_max=min(.35,main.cfg['vx_max']))
            self.detour = OmniLOS(pose[:2],points[-1],[],cfg,main.dt,main.arrive_n,
                                  via=points[:-1])
            self.revisions += 1
            main.stop()

    def rejoin(self, main):
        self.reset()
        main.stop()

    def safe(self, pose, command, xy):
        failure = self.arena.sweep(pose,command,xy)
        if failure:
            return failure
        if self.detour:
            # Track the commanded arc even while correcting heading.
            vx,vy,w = command
            prev = pose
            for i in range(1,4):
                t = .55*i/3
                a = w*t
                u,v = (math.sin(a)/w,(1-math.cos(a))/w) if abs(w)>1e-7 else (t,0.)
                dx,dy = rotate(u*vx-v*vy, v*vx+u*vy, pose[3])
                end = (pose[0]+dx,pose[1]+dy)
                if not self.latest.line(prev,end,tracking=True):
                    return 'UNKNOWN_OR_OCCUPIED'
                prev = end
        return ''
