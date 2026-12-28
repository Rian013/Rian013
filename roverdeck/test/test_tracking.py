import unittest
from types import SimpleNamespace
import numpy as np
import cv2
from roverdeck.core import camera, locate, World, Pilot
from roverdeck.vision import TAGS, Tracker
from sim.px4 import ned


class Tracking(unittest.TestCase):
    def test_heights(self):
        for h in [4.2,3,2,1,.2,0]:
            p = np.array([0.,0.,h])
            np.testing.assert_allclose(locate(camera(p,p[:2]),p),[0,0],atol=.01)

    def test_wrong_marker(self):
        other = np.pad(cv2.aruco.drawMarker(TAGS,8,160),120,constant_values=255)
        self.assertIsNone(locate(other,np.zeros(3)))

    def test_velocity(self):
        k = Tracker()
        for i in range(30):
            t = i*.05
            _,v = k.update(t,np.array([t,-t*.3]))
        np.testing.assert_allclose(v,[1.,-.3],atol=.005)
        with self.assertRaises(ValueError):
            k.update(t,np.zeros(2))

    def test_ned(self):
        self.assertEqual(ned(SimpleNamespace(x=1,y=2,z=-.52)),[2.,1.,.52])

    def test_seeded_flight(self):
        world, pilot = World(), Pilot()
        for _ in range(320):
            t,frame,p,_ = world.sense()
            result = world.advance(pilot.step(t,frame,world.measurement(p)))
            if result:
                break
        self.assertEqual(result[0],'landed')
        self.assertLess(result[2],.05)
