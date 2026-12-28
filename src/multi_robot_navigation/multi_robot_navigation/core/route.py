"""Decide where a verified field route may be traversed without stopping."""
import math

POLICIES = ('auto', 'pass', 'stop')


def groups(positions, nodes):
    """Return inclusive index ranges. nodes[i] describes positions[i+1]."""
    if len(nodes) != len(positions)-1 or len(positions) < 2:
        raise ValueError('Field route and topology do not agree')
    start = 0
    for i in range(1, len(positions)-1):
        node = nodes[i-1]
        policy = node.get('transit', 'auto')
        if policy not in POLICIES:
            raise ValueError(f'Unknown transit policy {policy}')
        a, b, c = positions[i-1:i+2]
        u = b.x-a.x, b.y-a.y
        v = c.x-b.x, c.y-b.y
        dot = u[0]*v[0]+u[1]*v[1]
        turn = abs(math.atan2(u[0]*v[1]-u[1]*v[0], dot))
        # No automatic rounding of corners on pre-existing routes.
        if ('operation' in node or policy == 'stop'
                or min(math.hypot(*u), math.hypot(*v)) < .10
                or turn > math.radians(90.01 if policy == 'pass' else 2.)):
            yield start, i
            start = i
    yield start, len(positions)-1
