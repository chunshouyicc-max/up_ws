"""Planar field LOS. Commands in base_link (+X forward, +Y left, CCW)."""
from math import atan2, cos, sin, hypot, sqrt, radians, dist


def wrap(a):
    return atan2(sin(a), cos(a))


def rotate(x, y, angle):
    c, s = cos(angle), sin(angle)
    return c*x-s*y, s*x+c*y


def cap(x, limit):
    return max(-limit, min(limit, x))


class OmniLOS:
    def __init__(self, start, goal, operations, cfg, dt, arrive_n):
        self.goal = goal
        self.start = start
        self.cfg, self.dt, self.arrive_n = cfg, dt, arrive_n
        dx, dy = goal[0]-start[0], goal[1]-start[1]
        self.length, self.course = hypot(dx, dy), atan2(dy, dx)
        self.op = next((op for op in operations if dist(goal[:3], op['goal'][:3]) < 1e-6
                        and abs(wrap(goal[3]-op['goal'][3])) < 1e-6), None)
        self.tool = self.op['tool'] if self.op else 'base'
        self.initial = None
        self.count, self.stamp = 0, None
        self.status = ''

    def step(self, pose, previous, stamp):
        x, y, z, yaw = pose
        gx, gy, gz, heading = self.goal
        cfg = self.cfg
        vmax, wmax = cfg['vx_max'], cfg['wz_max']
        acc, alpha = cfg['ax'], cfg['ayaw']
        if self.initial is None:
            self.initial = yaw
            self.last_yaw = yaw
        # Compare velocities in the same frame even while the chassis turns.
        px, py = rotate(*previous[:2], self.last_yaw-yaw)
        pw = previous[2]
        self.last_yaw = yaw
        delta = wrap(heading-self.initial)
        angle = wrap(heading-yaw)
        ex, ey = rotate(gx-x, gy-y, -self.course)
        radius = hypot(ex, ey)
        a, b = self.op['offset'] if self.op else (0., 0.)
        tx, ty = self.op['target'][:2] if self.op else (gx, gy)
        ux, uy = rotate(tx-x, ty-y, -yaw)
        ux, uy = ux-a, uy-b
        error = hypot(ux, uy)
        fine = ex <= .20 or self.length < .20
        if fine:
            # While far from final heading turn around base, not the extended tool.
            w = pw+cap(cap(cfg['k_yaw']*angle, wmax)-pw, alpha*self.dt)
            if abs(angle) < radians(15):
                # v_tool = v_base + omega cross r
                vx, vy = 1.4*ux+w*b, 1.4*uy-w*a
            else:
                bx, by = rotate(gx-x, gy-y, -yaw)
                vx, vy = 1.4*bx, 1.4*by
        else:
            # Smoothstep yaw vs measured path progress. Bound its peak derivative.
            u = max(0., min(1., 1.-ex/self.length))
            ref = self.initial + delta*u*u*(3-2*u)
            slope = delta*6*u*(1-u)/self.length
            look = max(cfg['l_min'], min(cfg['l_max'], ex))
            beta = cap(atan2(cfg['k_steer']*ey, look), radians(cfg['beta_cap_deg']))
            speed = min(vmax, sqrt(1.5*acc*ex), wmax*self.length/max(1.5*abs(delta), 1e-6))
            speed *= max(.15, cos(cap(wrap(ref-yaw), 1.5)))
            vx, vy = rotate(speed, 0., self.course+beta-yaw)
            along, _ = rotate(px, py, yaw-self.course)
            desired = cap(slope*along + cfg['k_yaw']*wrap(ref-yaw), wmax)
            w = pw+cap(desired-pw, alpha*self.dt)

        # Stop with braking margin. Limit field vector and angular slew together.
        speed_limit = min(vmax, sqrt(1.5*acc*radius), .28 if fine else vmax)
        factor = min(1., speed_limit/max(hypot(vx, vy), 1e-9))
        dx, dy = vx*factor-px, vy*factor-py
        scale = min(1., acc*self.dt/max(hypot(dx, dy), 1e-9))
        cmd = px+dx*scale, py+dy*scale, w
        settled = (max(radius, error) <= .015 and abs(angle) <= radians(1)
                   and abs(z-gz) <= .10 and hypot(*cmd[:2]) <= .025 and abs(cmd[2]) <= .03)
        if not settled or (self.stamp is not None and stamp < self.stamp):
            self.count = 0
        if settled and stamp != self.stamp:
            self.count += 1
        self.stamp = stamp
        self.status = (f"OMNI {'FINE' if fine else 'LOS'} tool={self.tool} "
                       f"base={radius:.3f} tool_xy={error:.3f} dz={z-gz:+.3f} m "
                       f"yaw_err={angle:+.3f} rad stable={self.count}/{self.arrive_n}")
        return cmd, self.count >= self.arrive_n
