"""Discrete multi-robot routing with conflict-based search."""
from heapq import heappop, heappush
from itertools import combinations, count

def at(path, t):
    return path[min(t, len(path) - 1)]

def route(floor, start, goal, bans):
    last = max((t for t, _, _ in bans), default=0)
    park = max((t for t, a, b in bans if a is None and b == goal), default=-1)
    def distance(p):
        return abs(p[0] - goal[0]) + abs(p[1] - goal[1])
    root = (start, 0)
    queue = [(distance(start), 0, start)]
    parent = {root: None}
    while queue:
        _, t, p = heappop(queue)
        if p == goal and t > park:
            path = []
            node = (p, t)
            while node is not None:
                path.append(node[0])
                node = parent[node]
            return path[::-1]
        if t >= last + len(floor) - 1:
            continue
        u = t + 1
        for dx, dy in ((1,0), (-1,0), (0,1), (0,-1), (0,0)):
            q = (p[0] + dx, p[1] + dy)
            if q not in floor or (q, u) in parent:
                continue
            if (u, None, q) in bans or (u, p, q) in bans:
                continue
            parent[q, u] = (p, t)
            heappush(queue, (u + distance(q), u, q))
    return None

def conflict(paths):
    for t in range(1, max(map(len, paths))):
        for i, j in combinations(range(len(paths)), 2):
            a, b = at(paths[i], t-1), at(paths[i], t)
            c, d = at(paths[j], t-1), at(paths[j], t)
            if b == d:
                return [(i, (t, None, b)), (j, (t, None, d))]
            if a == d and b == c:
                return [(i, (t, a, b)), (j, (t, c, d))]
    return None

def cost(paths):
    return sum(len(p) - 1 for p in paths)

def solve(floor, jobs, limit=2000):
    if not jobs or any(p not in floor for job in jobs for p in job):
        raise ValueError("Expected jobs on open cells")
    if any(len(set(side)) != len(jobs) for side in zip(*jobs)):
        raise ValueError("Duplicate starts or goals")
    paths = [route(floor, s, g, set()) for s, g in jobs]
    if None in paths:
        raise ValueError("Disconnected job")
    root = tuple(frozenset() for _ in jobs)
    serial = count()
    queue = [(cost(paths), next(serial), root, paths)]
    seen = {root}
    for expanded in range(1, limit + 1):
        if not queue:
            raise ValueError("No joint plan")
        _, _, rules, paths = heappop(queue)
        hit = conflict(paths)
        if hit is None:
            return paths, expanded
        for i, ban in hit:
            child = list(rules)
            child[i] = child[i].union([ban])
            key = tuple(child)
            if key in seen:
                continue
            seen.add(key)
            path = route(floor, *jobs[i], key[i])
            if path is not None:
                plan = paths.copy()
                plan[i] = path
                heappush(queue, (cost(plan), next(serial), key, plan))
    raise TimeoutError("Search budget reached")
