"""Grid coordinates are metres east and south. One decision tick is one second."""
from heapq import heappop, heappush
from math import cos, sin, dist, inf
from pathlib import Path

START = (16, 16)
EXITS = ((16, 31), (16, 0), (31, 15), (0, 17))
MOVES = ((0, 1), (0, -1), (1, 0), (-1, 0), (0, 0))
RADIUS = 0.30
MARGIN = 0.75
HORIZON = 6


def load(path):
    rows = Path(path).read_text().splitlines()[4:]
    assert len(rows) == 32 and all(len(row) == 32 for row in rows)
    return {(x, y) for y, row in enumerate(rows) for x, c in enumerate(row) if c == '.'}


def clearance(a, b, c, d):
    """Minimum simultaneous distance between two constant-speed segments."""
    x, y = a[0]-c[0], a[1]-c[1]
    u, v = b[0]-d[0]-x, b[1]-d[1]-y
    t = max(0, min(1, -(x*u+y*v)/(u*u+v*v or 1)))
    return ((x+t*u)**2 + (y+t*v)**2)**0.5


def astar(floor, start, goals=EXITS, forecast=()):
    """Shortest arrival under the supplied finite forecast, then static terrain."""
    goals = set(goals) & floor
    if start not in floor or not goals:
        return []
    horizon = max(0, len(forecast)-1)
    def h(p):
        return min(abs(p[0]-x)+abs(p[1]-y) for x,y in goals)
    root = (start, 0)
    parent = {root: None}
    best = {root: 0}
    queue = [(h(start), 0, root)]
    while queue:
        _, g, state = heappop(queue)
        if g != best[state]:
            continue
        p, t = state
        if p in goals:
            path = []
            while state is not None:
                path.append(state[0])
                state = parent[state]
            return path[::-1]
        for dx,dy in MOVES:
            q = p[0]+dx, p[1]+dy
            nxt = q, min(t+1, horizon)
            if q not in floor or best.get(nxt, inf) <= g+1:
                continue
            if t < horizon and clearance(p,q,forecast[t],forecast[t+1]) < MARGIN:
                continue
            best[nxt] = g+1
            parent[nxt] = state
            heappush(queue, (g+1+h(q), g+1, nxt))
    return []


def detect(floor, pose, ranges, angle, increment, max_range=10.0):
    """Reject returns on mapped walls. Estimate one disk center from nearest hit."""
    x,y,yaw = pose
    closest = inf
    center = None
    for i,r in enumerate(ranges):
        if not 0.05 < r < min(closest, max_range):
            continue
        a = yaw + angle + i*increment
        dx,dy = cos(a), -sin(a)
        # Test all touching cells, including grazing rays at wall corners.
        hx, hy = x+r*dx, y+r*dy
        if any((round(hx+u),round(hy+v)) not in floor
               for u in (-0.012,0.012) for v in (-0.012,0.012)):
            continue
        closest = r
        center = x+(r+RADIUS)*dx, y+(r+RADIUS)*dy
    return center


class Track:
    def __init__(self):
        self.prev = None
        self.velocity = (0., 0.)

    def update(self, point, now):
        if point is None:
            self.prev = None
            self.velocity = (0., 0.)
            return []
        v = (0., 0.)
        if self.prev:
            last, stamp = self.prev
            dt = now-stamp
            if 0.1 <= dt <= 1.6:
                v = tuple(max(-1., min(1., (p-q)/dt)) for p,q in zip(point,last))
        self.prev = point, now
        self.velocity = v
        return [(point[0]+t*v[0], point[1]+t*v[1]) for t in range(HORIZON+1)]
