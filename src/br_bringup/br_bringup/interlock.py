"""Training-only preview interlock. No motor, radio or emergency-stop interface."""
import math
from collections import deque
import numpy as np
from scipy.spatial.transform import Rotation


def displacement(a, b):
    return (np.linalg.norm(a[:3, 3]-b[:3, 3]),
            Rotation.from_matrix(a[:3, :3].T @ b[:3, :3]).magnitude())


class Interlock:
    """Use monotonic seconds for deadlines and sensor nanoseconds for observations."""
    def __init__(self, mapped, loop_free=False):
        self.mapped = mapped
        self.expected_source = 'localization' if mapped else ('odom' if loop_free else 'slam')
        self.deadline = None
        self.earliest = 0.
        self.forced = False
        self.epoch = 0
        self.state = 'CHECK'
        self.reason = 'startup'
        self.goal = ''
        self.interrupted = ''
        self.completed = []
        self.pending_stop = False
        self.reset_observations()

    def reset_observations(self):
        self.source = 'waiting'
        self.fixes = 0
        self.armed_this_epoch = False
        self.ready = {}
        self.stamps = {}
        self.samples = deque(maxlen=200)
        self.anchor = None
        self.last = None
        self.needs_reset = False
        self.warning = 'waiting_for_scan'
        self.healthy_since = None
        self.pending_stop = False
        self.epoch += 1

    def invalid(self, why, reset=False):
        self.healthy_since = None
        self.needs_reset |= reset
        if (self.state == 'HOLD' and self.reason == 'remote_pause'
                and why not in ('awaiting_cancel_ack','stabilizing')):
            self.reason = why
        if why in ('icp','stale_icp','blocked','reacquiring') or (self.mapped and why == 'quality'):
            self.fixes = 0
        if self.state == 'RUN':
            self.hold(why)
        if reset and self.state not in ('END', 'CARRY'):
            self.reason = why
            self.state = 'LOCKED'

    def hold(self, why):
        if self.state in ('END', 'CARRY'):
            return
        if self.goal:
            self.interrupted = self.goal
        self.goal = ''
        if self.state == 'RUN':
            self.pending_stop = True
            self.anchor = self.last
        self.state = 'LOCKED' if self.needs_reset else 'HOLD'
        self.reason = why
        self.healthy_since = None

    def signal(self, key, value, now):
        self.ready[key] = now if value else -math.inf
        if not value:
            self.invalid(key)

    def sample(self, ns, base, now):
        if not np.isfinite(base).all():
            self.invalid('invalid_pose', True)
            return
        if self.last is not None:
            dt = (ns-self.stamps['odom'])*1e-9
            if dt <= 0. or dt > .35:
                self.invalid('odom_clock_or_gap', True)
                return
            distance, angle = displacement(self.last, base)
            # Screening limits for the BR preview, not hardware speed limits.
            if distance > .04 + 2.5*dt or angle > math.radians(3) + 3*dt:
                self.invalid('odom_jump', True)
        if self.anchor is not None:
            distance, angle = displacement(self.anchor, base)
            if distance > .05 or angle > math.radians(4):
                self.invalid('moved_during_hold', True)
        self.samples.append((now, base))
        while len(self.samples)>1 and self.samples[1][0] <= now-.6:
            self.samples.popleft()
        self.last = base
        self.stamps['odom'] = ns
        self.signal('odom', True, now)

    def fix(self, ns, now):
        if ns <= self.stamps.get('icp', -1):
            self.signal('icp', False, now)
            return
        if ns-self.stamps.get('icp',ns) > 1600000000:
            self.fixes = 0
        self.fixes += 1
        self.stamps['icp'] = ns
        self.signal('icp', True, now)

    def quality(self, ns, reason, now):
        if ns <= self.stamps.get('quality', -1):
            reason = 'quality_clock'
        self.stamps['quality'] = ns
        self.warning = reason
        self.signal('quality', not reason, now)
        # The competition clock survives a carry. Evidence from an inactive
        # filter during its cold start must not be confused with motion loss.
        # All bad frames still clear readiness and the stabilization window.
        if reason and self.armed_this_epoch and self.state in ('RUN','HOLD'):
            # Motion during a blind odometry interval cannot be certified from
            # the returned pose itself. Require a new anchor for SLAM.
            if not self.mapped and reason != 'initializing':
                self.invalid(reason, True)
            if self.reason == 'quality':
                self.reason = reason

    def finish(self):
        self.hold('end')
        self.state, self.reason, self.goal = 'END', 'end', ''

    def tick(self, now):
        if self.state != 'END' and self.deadline is not None and now >= self.deadline:
            self.finish()
        if self.state in ('END','CARRY'):
            return self.state
        required = {'odom': .35, 'quality': .35, 'planner': .35, 'controller': .35}
        if self.mapped:
            required['icp'] = 1.6
        reason = ''
        if self.needs_reset:
            reason = self.reason
        elif self.source != self.expected_source:
            reason = self.source
        elif self.pending_stop:
            reason = 'awaiting_cancel_ack'
        else:
            for k, ttl in required.items():
                if now-self.ready.get(k, -math.inf) >= ttl:
                    reason = (self.warning if k=='quality' else '') or 'stale_'+k
                    break
        if not reason and self.mapped and self.fixes < 2:
            reason = 'need_two_matches'
        if not reason and abs(self.stamps['odom']-self.stamps['quality']) > 150000000:
            reason = 'scan_mismatch'
        if reason:
            self.invalid(reason, reason=='stale_odom' and self.last is not None)
            return reason
        if self.state != 'RUN':
            if not self.samples or now-self.samples[0][0] < .5:
                return 'stationary_window'
            for _, sample in self.samples:
                d,a = displacement(self.last, sample)
                if d > .02 or a > math.radians(2):
                    self.healthy_since = None
                    return 'not_stationary'
        if self.healthy_since is None:
            self.healthy_since = now
        if now-self.healthy_since < .35:
            return 'stabilizing'
        if now < self.earliest:
            return 'penalty'
        return ''

    def start(self, now):
        # A separate, deliberate start input is mandatory after each hold.
        if self.state not in ('CHECK', 'HOLD') or self.tick(now):
            return False
        self.state, self.reason, self.anchor = 'RUN', '', None
        self.armed_this_epoch = True
        self.forced = False
        if self.deadline is None:
            self.deadline = now+180.
        return True

    def carry(self, forced):
        if self.state not in ('HOLD','LOCKED') or self.deadline is None:
            return False
        self.forced |= forced
        self.state, self.reason = 'CARRY', 'forced' if self.forced else 'voluntary'
        return True

    def placed(self, now):
        if self.tick(now) != 'CARRY':
            return False
        self.earliest = now+(15. if self.forced else 0.)
        self.reset_observations()
        self.state, self.reason = 'CHECK', 'new_session'
        return True

    def accept_goal(self, goal, now):
        if self.state != 'RUN' or self.tick(now) or not goal or self.goal:
            return False
        self.goal = goal
        return True

    def result(self, goal, status, now):
        if self.state != 'RUN' or self.tick(now) or self.goal != goal or not goal:
            return False
        if status == 'ARRIVED':
            self.completed.append(goal)
            self.goal = ''
        elif status in ('FAILED','LOCKED','BLOCKED'):
            self.hold('navigation_'+status)
        return True
