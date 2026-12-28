"""Braking envelope + bounded vector acceleration and jerk at fixed control period."""
from collections import deque
from math import ceil, dist, hypot, isfinite, sin, sqrt


def transition_speed(cfg, turn):
    # Lower speed when switching tangents. A straight PASS has no local brake.
    if abs(turn) < 1e-6:
        return cfg['vx_max']
    return min(cfg['vx_max'], sqrt(cfg['ax']*cfg['corner_radius']/abs(sin(turn/2))))


def reachable(acc, remaining, end_speed=0.):
    return sqrt(end_speed**2 + 1.5*acc*max(0., remaining))


class SpeedProfile:
    """Ramp in field axes, then average N ramp samples. Jerk <= 2*a/(N*dt)."""
    def __init__(self, cfg, dt):
        self.cfg, self.dt = cfg, dt
        for key in ('ax','ayaw','vx_max','wz_max','jerk','yaw_jerk','corner_radius',
                    'omni_look_min','omni_look_max'):
            if not isfinite(cfg[key]) or cfg[key] <= 0:
                raise ValueError(f'Invalid motion limit {key}')
        for key in ('look_time','cross_gain','feedback_gain'):
            if not isfinite(cfg[key]) or cfg[key] < 0:
                raise ValueError(f'Invalid feedback or preview gain {key}')
        if cfg['omni_look_min'] > cfg['omni_look_max']:
            raise ValueError('Invalid lookahead range')
        self.n = ceil(2*cfg['ax']/(dt*cfg['jerk']))
        self.m = ceil(2*cfg['ayaw']/(dt*cfg['yaw_jerk']))
        if max(self.n, self.m)*dt > .5:
            raise ValueError('Jerk filter delay too large')
        self.reset()

    def reset(self):
        self.linear = deque(maxlen=self.n)
        self.angular = deque(maxlen=self.m)

    def yaw(self, desired, previous):
        cfg = self.cfg
        bound = cfg['ayaw']*self.dt
        value = max(-cfg['wz_max'], min(cfg['wz_max'], desired))
        last = self.angular[-1] if self.angular else previous
        ramp = last + max(-bound, min(bound, value-last))
        # From rest prefill with zeros. On an externally overridden nonzero
        # command rebase on the first acceleration-limited sample.
        if not self.angular:
            self.angular.extend([ramp if previous else 0.]*self.m)
        self.angular.append(ramp)
        return sum(self.angular)/self.m

    def velocity(self, desired, previous):
        cfg = self.cfg
        scale = min(1., cfg['vx_max']/max(1e-9, hypot(*desired)))
        target = desired[0]*scale, desired[1]*scale
        last = self.linear[-1] if self.linear else previous
        step = min(1., cfg['ax']*self.dt/max(1e-9, dist(target, last)))
        ramp = tuple(p+step*(v-p) for p, v in zip(last, target))
        if not self.linear:
            self.linear.extend([ramp if any(previous) else previous]*self.n)
        self.linear.append(ramp)
        return tuple(sum(axis)/self.n for axis in zip(*self.linear))
