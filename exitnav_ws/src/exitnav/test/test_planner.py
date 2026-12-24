import unittest
from collections import deque
from pathlib import Path
from xml.etree import ElementTree as ET
from exitnav.core import START, EXITS, astar, clearance, detect, load
from exitnav.sim import Sensor, STEP, run

ROOT = Path(__file__).resolve().parents[1]
F = load(ROOT/'maps/random-32-32-10.map')


class TestPlanner(unittest.TestCase):
    def test_oracle(self):
        # Reverse multi-source BFS computes the distance field once.
        distance = {g:0 for g in EXITS}
        queue = deque(EXITS)
        while queue:
            x,y = queue.popleft()
            for q in [(x+1,y),(x-1,y),(x,y+1),(x,y-1)]:
                if q in F and q not in distance:
                    distance[q] = distance[x,y]+1
                    queue.append(q)
        for start in F:
            p = astar(F,start)
            self.assertEqual(len(p)-1,distance.get(start,-1))
            if p:
                self.assertEqual(p[0],start)
                self.assertIn(p[-1], EXITS)
                self.assertTrue(set(p)<=F)
                self.assertTrue(all(abs(x-a)+abs(y-b)==1 for (x,y),(a,b) in zip(p,p[1:])))

    def test_closures(self):
        for i,expected in enumerate([15,16,17,18]):
            route = astar(F,START,sorted(EXITS,key=lambda g:len(astar(F,START,[g])))[i:])
            self.assertEqual(len(route)-1,expected)
        self.assertEqual(astar(F,START,[]),[])
        self.assertEqual(astar({(0,0),(2,0)},(0,0),[(2,0)]),[])

    def test_wait_and_swap(self):
        self.assertEqual(clearance((0,0),(1,0),(1,0),(0,0)),0.)
        p = astar({(0,0),(1,0)},(0,0),[(1,0)],[(1,1),(1,0),(1,-2)])
        self.assertEqual(p,[(0,0),(0,0),(1,0)])

    def test_walls(self):
        sensor = Sensor(F)
        for pos in [START,(16,17),(16,18),(16,23),(15,26)]:
            self.assertIsNone(detect(F,(*pos,0),sensor.walls_at(pos),0,STEP))

    def test_crossing(self):
        sensor = Sensor(F)
        self.assertEqual(run(F,sensor,'static',0,1)[0]['status'],'contact')
        row,trace = run(F,sensor,'predictive',0,1)
        self.assertEqual(row['status'],'arrived')
        self.assertGreaterEqual(row['min_distance'],.6)
        self.assertIsNone(trace[1]['detection'])
        self.assertEqual(trace[5]['robot'],(15,20))

    def test_world(self):
        world = ET.parse(ROOT/'worlds/exitnav.world')
        names = [m.get('name') for m in world.findall('.//model')]
        self.assertEqual(len(set(names)),len(names))
        self.assertEqual(sum(n.startswith('wall_') for n in names),102)
        self.assertTrue({'robot','actor','exit_3'} <= set(names))
