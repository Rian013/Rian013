import unittest
import numpy as np
from roverdeck.core import World, Pilot, locate, camera


class TestDeck(unittest.TestCase):
    def test_projection(self):
        p = np.array([1.,2.,3.])
        d = np.array([.4,2.8])
        np.testing.assert_allclose(locate(camera(p,d),p),d,atol=.008)

    def test_blackout(self):
        w, pilot = World(), Pilot()
        for i in range(100):
            cmd = pilot.step(*w.sense()[:3])
            if 80 <= i < 92:
                np.testing.assert_array_equal(cmd,np.zeros(3))
            if 92 <= i < 100:
                self.assertEqual(cmd[2],0)
            w.advance(cmd)

    def test_landing(self):
        w, pilot = World(), Pilot()
        while True:
            result = w.advance(pilot.step(*w.sense()[:3]))
            if result:
                self.assertEqual(result[0],'landed')
                return
