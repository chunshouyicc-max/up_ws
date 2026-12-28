"""Planar field LOS. Commands in base_link (+X forward, +Y left, CCW)."""
from math import atan2, cos, sin, hypot, radians, dist
from .sweep import approach_limit
from .speed_profile import SpeedProfile, reachable, transition_speed


def wrap(a):
    return atan2(sin(a), cos(a))


def rotate(x, y, angle):
    c, s = cos(angle), sin(angle)
    return c*x-s*y, s*x+c*y


def cap(x, limit):
    return max(-limit, min(limit, x))


class OmniLOS:
    def __init__(self, start, goal, operations, cfg, dt, arrive_n, *, via=()):
        self.goal = goal
        self.cfg, self.dt, self.arrive_n = cfg, dt, arrive_n
        self.profile = SpeedProfile(cfg, dt)
        self.points = [*via, goal]
        self.legs = []
        for end in self.points:
            dx, dy = end[0]-start[0], end[1]-start[1]
            self.legs.append((hypot(dx, dy), atan2(dy, dx)))
            start = end[:2]
        self.index = 0
        self.op = next((op for op in operations if dist(goal[:3], op['goal'][:3]) < 1e-6
                        and abs(wrap(goal[3]-op['goal'][3])) < 1e-6), None)
        self.tool = self.op['tool'] if self.op else 'base'
        self.initial = None
        self.count, self.stamp = 0, None
        self.last_cmd = None
        self.look = self.cross = self.remaining = 0.
        self.status = ''

    def stop(self):
        self.profile.reset()
        self.count = 0
        self.last_cmd = None

    def _prepare(self, yaw):
        self.initial = yaw
        self.end_speeds = [0.]*len(self.points)
        self.corners = [0.]*len(self.points)
        self.yaw_limits = []
        for point, (length, _) in zip(self.points, self.legs):
            turn = abs(wrap(point[3]-yaw))
            self.yaw_limits.append(self.cfg['wz_max']*length/max(1.5*turn, 1e-6))
            yaw = point[3]
        # Backward pass propagates upcoming turns/stop through short edges.
        for i in reversed(range(len(self.legs)-1)):
            length, course = self.legs[i+1]
            angle = wrap(course-self.legs[i][1])
            self.corners[i] = angle
            self.end_speeds[i] = min(transition_speed(self.cfg, angle), self.yaw_limits[i+1],
                                     reachable(self.cfg['ax'], length, self.end_speeds[i+1]))

    def _locate(self, x, y):
        while True:
            i = self.index
            length, course = self.legs[i]
            end = self.points[i]
            ex, ey = rotate(end[0]-x, end[1]-y, -course)
            last = i == len(self.points)-1
            entry = min(.025, .25*length) if self.corners[i] else 0.
            if last or ex > entry or abs(ey) > .075:
                self.remaining, self.cross = ex, ey
                return length, course, end, ex, ey, last
            self.index += 1

    def step(self, pose, previous, stamp, *, measured=None, obstacles=None):
        x, y, z, yaw = pose
        gx, gy, gz, heading = self.goal
        cfg = self.cfg
        vmax = cfg['vx_max']
        # External stop or clamping overrides the internal profile immediately.
        if self.last_cmd is not None and dist(previous, self.last_cmd) > 1e-7:
            self.profile.reset()
        if self.initial is None:
            self._prepare(yaw)
            self.last_yaw = yaw
        prev_world = rotate(*previous[:2], self.last_yaw)
        px, py = rotate(*prev_world, -yaw)
        pw = previous[2]
        self.last_yaw = yaw
        length, course, end, ex, ey, last = self._locate(x, y)
        i = self.index
        angle = wrap(heading-yaw)
        radius = hypot(gx-x, gy-y)
        a, b = self.op['offset'] if self.op else (0., 0.)
        tx, ty = self.op['target'][:2] if self.op else (gx, gy)
        ux, uy = rotate(tx-x, ty-y, -yaw)
        ux, uy = ux-a, uy-b
        error = hypot(ux, uy)
        fine = last and (ex <= .20 or length < .20)
        self.look = 0.
        parking = (last and max(radius, error) <= .015 and abs(angle) <= radians(1))
        if parking:
            vx = vy = vlim = 0.
            w = self.profile.yaw(0., pw)
        elif not last and ex <= 0 and abs(ey) > .075:
            # Missed a via point laterally: recover it instead of driving past.
            w = self.profile.yaw(cfg['k_yaw']*wrap(end[3]-yaw), pw)
            vx, vy = rotate(ex, ey, course-yaw)
            vlim = .15
        elif fine:
            w = self.profile.yaw(cfg['k_yaw']*angle, pw)
            if abs(angle) < radians(15):
                vx, vy = 1.4*ux+w*b, 1.4*uy-w*a
            else:
                bx, by = rotate(gx-x, gy-y, -yaw)
                vx, vy = 1.4*bx, 1.4*by
            vlim = min(.28, reachable(cfg['ax'], radius))
        else:
            start_yaw = self.initial if i == 0 else self.points[i-1][3]
            delta = wrap(end[3]-start_yaw)
            u = max(0., min(1., 1.-ex/length))
            ref = start_yaw + delta*u*u*(3-2*u)
            slope = delta*6*u*(1-u)/length
            velocity = measured if measured is not None else (px, py, pw)
            look = cfg['omni_look_min'] + cfg['look_time']*hypot(*velocity[:2]) - cfg['cross_gain']*abs(ey)
            if self.corners[i]:
                look = min(look, ex)
            self.look = max(cfg['omni_look_min'], min(cfg['omni_look_max'], look))
            beta = cap(atan2(cfg['k_steer']*ey, self.look), radians(cfg['beta_cap_deg']))
            braking = ex
            if self.corners[i]:
                braking -= cfg['corner_radius'] + .15*hypot(px, py)
            vlim = min(vmax, self.yaw_limits[i], reachable(cfg['ax'], braking, self.end_speeds[i]))
            if i and abs(self.corners[i-1]) > .02:
                # Allow the velocity vector to turn before accelerating away.
                vlim = min(vlim, reachable(cfg['ax'], length-ex, self.end_speeds[i-1]))
            speed = vlim*max(.15, cos(cap(wrap(ref-yaw), 1.5)))
            vx, vy = rotate(speed, 0., course+beta-yaw)
            along, _ = rotate(*velocity[:2], yaw-course)
            w = self.profile.yaw(slope*along + cfg['k_yaw']*wrap(ref-yaw), pw)
        if measured is not None and not fine:
            # Only compensate bounded tracking error; do not integrate wheel slip.
            gain = min(1., abs(ey)/.04)*cfg['feedback_gain']
            vx += gain*cap(px-measured[0], .20)
            vy += gain*cap(py-measured[1], .20)
        if obstacles is not None:
            vlim = min(vlim, approach_limit(obstacles, vx, vy, cfg['ax']))
        scale = min(1., vlim/max(hypot(vx, vy), 1e-9))
        desired = rotate(vx*scale, vy*scale, yaw)
        world = self.profile.velocity(desired, prev_world)
        cmd = (*rotate(*world, -yaw), w)
        self.last_cmd = cmd
        quiet = measured is None or (hypot(*measured[:2]) <= .05 and abs(measured[2]) <= .06)
        settled = (last and quiet and max(radius, error) <= .015 and abs(angle) <= radians(1)
                   and abs(z-gz) <= .10 and hypot(*cmd[:2]) <= .025 and abs(cmd[2]) <= .03)
        if not settled or (self.stamp is not None and stamp < self.stamp):
            self.count = 0
        if settled and stamp != self.stamp:
            self.count = min(self.arrive_n, self.count + 1)
        self.stamp = stamp
        self.status = (f"OMNI {'FINE' if fine else 'LOS'} tool={self.tool} "
                       f"leg={i+1}/{len(self.points)} look={self.look:.2f} "
                       f"base={radius:.3f} tool_xy={error:.3f} dz={z-gz:+.3f} m "
                       f"yaw_err={angle:+.3f} rad stable={self.count}/{self.arrive_n}")
        return cmd, self.count >= self.arrive_n and hypot(*cmd[:2]) < 1e-6 and abs(cmd[2]) < 1e-6
