import unittest
from itertools import permutations, product
from heapq import heappop, heappush
from cases import CASES, floor
from planner import solve, cost, conflict, route

def oracle(cells, starts, goals):
    queue = [(0, starts, (False, False))]
    seen = set()
    while queue:
        total, pair, done = heappop(queue)
        if pair == goals:
            return total
        if (pair, done) in seen:
            continue
        seen.add((pair, done))
        options = []
        for p, g, parked in zip(pair, goals, done):
            moves = [(p, True)] if p == g else []
            if not parked:
                for q in cells:
                    if abs(p[0]-q[0]) + abs(p[1]-q[1]) <= 1:
                        moves.append((q, False))
            options.append(moves)
        for (a, x), (b, y) in product(*options):
            if a != b and (b, a) != pair:
                heappush(queue, (total + 2 - x - y, (a,b), (x,y)))

class Tests(unittest.TestCase):
    def test_exact(self):
        cells = floor(["...", "..."])
        for s, g in product(permutations(sorted(cells), 2), repeat=2):
            paths, _ = solve(cells, list(zip(s,g)))
            self.assertEqual(cost(paths), oracle(cells,s,g), (s,g))

    def test_maps(self):
        for rows, jobs in CASES.values():
            cells = floor(rows)
            paths, _ = solve(cells, jobs)
            for p, job in zip(paths, jobs):
                self.assertEqual((p[0], p[-1]), job)
                self.assertTrue(set(p) <= cells)
            prev = [p[0] for p in paths]
            for t in range(1, max(map(len, paths))):
                now = [p[t] if t < len(p) else p[-1] for p in paths]
                self.assertEqual(len(set(now)), len(jobs))
                for a,b in zip(prev, now):
                    self.assertLessEqual(abs(a[0]-b[0])+abs(a[1]-b[1]), 1)
                    if a != b:
                        self.assertNotIn((b,a), zip(prev, now))
                prev = now

    def test_boundaries(self):
        a, b = (0,0), (1,0)
        self.assertTrue(conflict([[a,b], [b,a]]))
        self.assertTrue(conflict([[a], [b,b,a]]))
        self.assertEqual(route({a,b},a,b,{(2,None,b)})[-1], b)
        self.assertEqual(len(route({a,b},a,b,{(2,None,b)})), 4)
        with self.assertRaises(TimeoutError):
            solve({a,b}, [(a,b),(b,a)], limit=8)
        with self.assertRaises(ValueError):
            solve({a,b}, [(a,b),(b,b)])
        with self.assertRaises(ValueError):
            solve({a,(3,0)}, [(a,(3,0))])
