import json
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock
from exitnav.core import load,EXITS,Track
from exitnav.escort import extend,replay,verify
from exitnav.sim import Sensor, STEP
from exitnav.node import Navigator,LaserScan

ROOT=Path(__file__).resolve().parents[1]
FLOOR=load(ROOT/'maps/random-32-32-10.map')


class TestEscort(unittest.TestCase):
    def test_everyone_crosses(self):
        frames=replay(json.loads((ROOT/'results/predictive.json').read_text()))
        self.assertEqual([r['t'] for r in frames if r['departed']==4],[22])
        self.assertGreater(verify(frames,FLOOR),.7)
        with self.assertRaises(ValueError):
            verify(frames[:18],FLOOR)

    def test_reject_contact(self):
        frames=replay(json.loads((ROOT/'results/predictive.json').read_text()))
        frames[1]['group'][1]=frames[1]['group'][2]
        with self.assertRaises(ValueError):
            verify(frames,FLOOR)

    def test_extensions(self):
        self.assertEqual([extend(p,5) for p in EXITS],[(16,36),(16,-5),(36,15),(-5,17)])

    def test_mid_step_yield(self):
        scan=LaserScan()
        scan.angle_increment=STEP
        scan.range_max=10.
        node=SimpleNamespace(pose=(16.,19.8,0.),target=(16,20),now=lambda:4.,
            scan=scan,odom_time=4.,scan_time=4.,vel=Mock(),goals=EXITS,
            floor=FLOOR,track=Track(),next_plan=5.)
        sensor=Sensor(FLOOR)
        for x,expected in [(15.,True),(18.,False)]:
            scan.ranges=sensor.scan((16,19.8),(x,21)).tolist()
            Navigator.tick(node)
            self.assertEqual(node.vel.publish.call_args.args[0].linear.y==0.,expected)
