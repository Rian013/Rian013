"""Exercise ROS messages without relying on discovery or UDP."""
import unittest
from types import SimpleNamespace
from unittest.mock import Mock
from pathlib import Path
from exitnav.core import EXITS, Track, load
from exitnav.sim import Sensor, STEP
from exitnav.node import Navigator, Crossing, LaserScan, Odometry, Int32MultiArray


class TestAdapter(unittest.TestCase):
    def test_replan(self):
        floor = load(Path(__file__).resolve().parents[1]/'maps/random-32-32-10.map')
        node = SimpleNamespace(floor=floor,now=lambda:1.,vel=Mock(),path=Mock(),
            get_clock=Mock(),target=None,goals=EXITS,next_plan=0.,track=Track())
        odom = Odometry()
        node.get_clock.return_value.now.return_value.to_msg.return_value = odom.header.stamp
        odom.pose.pose.position.x,odom.pose.pose.position.y = 16.,-16.
        odom.pose.pose.orientation.w = 1.
        Navigator.odom(node,odom)
        scan = LaserScan()
        scan.angle_increment = STEP
        scan.range_max = 10.
        scan.ranges = Sensor(floor).scan((16,16),(11,21)).tolist()
        Navigator.lidar(node,scan)
        Navigator.tick(node)
        self.assertLess(node.vel.publish.call_args.args[0].linear.y,0)
        self.assertEqual(node.path.publish.call_args.args[0].poses[-1].pose.position.y,-31.)
        node.target = None
        Navigator.closed(node,Int32MultiArray(data=[0]))
        Navigator.tick(node)
        self.assertGreater(node.vel.publish.call_args.args[0].linear.y,0)
        node.now = lambda:2.
        Navigator.tick(node)
        self.assertEqual(node.vel.publish.call_args.args[0].linear.y,0.)
        Navigator.closed(node,Int32MultiArray(data=[0,1,2,3]))
        self.assertFalse(node.goals)

    def test_fixture(self):
        driver = SimpleNamespace(sign=1.,vel=Mock())
        msg = Odometry()
        msg.pose.pose.position.x = 21.
        Crossing.move(driver,msg)
        self.assertEqual(driver.vel.publish.call_args.args[0].linear.x,-1.)
