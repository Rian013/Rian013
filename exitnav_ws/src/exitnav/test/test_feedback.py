"""Drive the actual ROS callbacks against an ideal 20 Hz velocity integrator."""
import math
from types import SimpleNamespace
from unittest.mock import Mock
from unittest import TestCase
from pathlib import Path
from exitnav.core import Track, load, EXITS
from exitnav.node import Navigator, Escort, Odometry, LaserScan
from exitnav.sim import Sensor, STEP, actor


class Command:
    def publish(self,msg):
        self.v=(msg.linear.x,-msg.linear.y)

    def step(self,p):
        return tuple(x+.05*v for x,v in zip(p,self.v))


class Feedback(TestCase):
    def test_closed_loop(self):
        floor=load(Path(__file__).resolve().parents[1]/'maps/random-32-32-10.map')
        sensor=Sensor(floor)
        stamp=Odometry().header.stamp
        clock=SimpleNamespace(now=lambda:SimpleNamespace(
            nanoseconds=int(t*1e9),to_msg=lambda:stamp))
        robot=SimpleNamespace(pose=None,floor=floor,track=Track(),target=None,
            get_clock=lambda:clock,now=lambda:t,next_plan=0.,goals=EXITS,
            vel=Command(),path=Mock(),release_goal=None)
        escort=SimpleNamespace(poses={},outputs={i:Command() for i in range(1,5)},
            distance=0.,trail=[(-float(i),(16.,16.-i)) for i in range(4,-1,-1)],
            get_clock=lambda:clock)
        group=[(16.,16.-i) for i in range(5)]
        closest=100.
        scan=LaserScan()
        scan.angle_increment=STEP
        scan.range_max=10.
        for k in range(800):
            t=k*.05
            obs=actor(t,0,1.)
            msg=Odometry()
            msg.pose.pose.position.x=group[0][0]
            msg.pose.pose.position.y=-group[0][1]
            msg.pose.pose.orientation.w=1.
            Navigator.odom(robot,msg)
            scan.ranges=sensor.scan(group[0],obs).tolist()
            Navigator.lidar(robot,scan)
            Navigator.tick(robot)
            Escort.follow(escort,msg)
            escort.poses={i:(*group[i],0.) for i in range(1,5)}
            Escort.tick(escort)
            self.assertGreater(min(math.dist(a,b) for a,b in zip(group,group[1:])),.54)
            closest=min(closest,*(math.dist(p,obs) for p in group))
            group=[robot.vel.step(group[0])]+[
                out.step(group[i]) for i,out in escort.outputs.items()]
            if all(p[1]>31.5 for p in group):
                break
        self.assertGreater(closest,.605)
        self.assertTrue(all(y>31.5 for x,y in group),group)
