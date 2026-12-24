import unittest
from bench import *

class Checks(unittest.TestCase):
    def test_geometry(self):
        for goal in [120+170j, 500j, -230+30j, 0j]:
            q = (0, 0)
            for _ in range(100):
                new = move(q, goal)
                self.assertLessEqual(max(abs(a-b) for a,b in zip(new,q)), .040001)
                q = new
            expected = goal if abs(goal)<=360 else 360j
            self.assertAlmostEqual(abs(tip(q)-expected), 0)

    def test_gating(self):
        a = Tracker("Predictive")
        self.assertEqual(a.tick(0,None), "hold")
        a.tick(1,(1,100j))
        self.assertEqual(a.tick(3,(3,300j)), "reject")
        self.assertEqual(a.tick(16,None), "coast")
        q = a.q
        self.assertEqual(a.tick(17,None), "hold")
        self.assertEqual(a.q,q)
        self.assertEqual(a.tick(30,(30,300j)), "hold")
        self.assertEqual(a.tick(32,(32,120j)), "hold")
        self.assertEqual(a.tick(34,(34,121j)), "update")

    def test_replay(self):
        rows, scores = trial("Lag",0)
        self.assertEqual((rows,scores),trial("Lag",0))
        self.assertTrue(all(r[1] is None for r in rows[:8]))
        self.assertEqual(rows[8][1],trial("Clean",0)[0][0][1])
        self.assertLess(scores[2],scores[0])
