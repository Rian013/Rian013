"""Two ROS nodes in lockstep. Image and position share simulation timestamps."""
import csv
import time
import rclpy
from rclpy.node import Node
from rclpy.executors import SingleThreadedExecutor
from geometry_msgs.msg import PointStamped, TwistStamped
from sensor_msgs.msg import Image
import numpy as np
from .core import World, Pilot, DT, N
from .display import MarkerArray, markers


def key(msg):
    s = msg.header.stamp
    return s.sec*10**9+s.nanosec


class Controller(Node):
    def __init__(self):
        super().__init__('deck_pilot')
        self.pilot = Pilot()
        self.pending = {}
        self.pub = self.create_publisher(TwistStamped, '/roverdeck/cmd', 5)
        for typ, topic in [(Image,'camera'),(PointStamped,'position')]:
            self.create_subscription(typ, '/roverdeck/'+topic, self.receive, 5)

    def receive(self, msg):
        stamp = key(msg)
        pair = self.pending.setdefault(stamp,{})
        pair[type(msg)] = msg
        if len(pair)!=2:
            return
        self.pending.pop(stamp)
        p = pair[PointStamped].point
        frame = np.frombuffer(pair[Image].data,np.uint8).reshape(N,N,3)
        cmd = TwistStamped()
        cmd.header = pair[PointStamped].header
        v = cmd.twist.linear
        v.x,v.y,v.z = map(float,self.pilot.step(stamp/1e9,frame,np.array([p.x,p.y,p.z])))
        self.pub.publish(cmd)


class Simulator(Node):
    def __init__(self, writer):
        super().__init__('deck_world')
        self.world = World()
        self.view = self.create_publisher(MarkerArray,"/roverdeck/view",2)
        self.trail = []
        self.writer = writer
        self.result = None
        self.cam = self.create_publisher(Image,'/roverdeck/camera',5)
        self.pose = self.create_publisher(PointStamped,'/roverdeck/position',5)
        self.sub = self.create_subscription(TwistStamped,'/roverdeck/cmd',self.move,5)
        self.waiting = False
        self.create_timer(DT,self.tick)

    def tick(self):
        if self.waiting or not (self.cam.get_subscription_count() and self.pose.get_subscription_count()
                                and self.count_publishers('/roverdeck/cmd')):
            return
        t,frame,p,_ = self.world.sense()
        img = Image(height=N,width=N,encoding='bgr8',step=N*3,data=frame.tobytes())
        point = PointStamped()
        point.point.x,point.point.y,point.point.z = map(float,self.world.measurement(p))
        for msg, name in [(img,'down_camera'),(point,'world')]:
            msg.header.frame_id = name
            msg.header.stamp.sec,msg.header.stamp.nanosec = divmod(round(t*1e9),10**9)
        self.waiting = True
        self.cam.publish(img)
        self.pose.publish(point)

    def move(self,msg):
        t,_,p,d = self.world.sense()
        if not self.waiting or key(msg)!=round(t*1e9):
            return
        v = msg.twist.linear
        cmd = np.array([v.x,v.y,v.z])
        self.view.publish(markers(p,d,self.trail))
        self.writer.writerow([t,*p,*d,*cmd])
        self.result = self.world.advance(cmd)
        self.waiting = False
        if self.result:
            t,_,p,d = self.world.sense()
            self.view.publish(markers(p,d,self.trail))
            self.writer.writerow([t,*p,*d,0,0,0])


def main():
    rclpy.init()
    with open('flight.csv','w') as f:
        writer = csv.writer(f)
        writer.writerow('t x y z deck_x deck_y vx vy vz'.split())
        sim, pilot = Simulator(writer), Controller()
        executor = SingleThreadedExecutor()
        executor.add_node(sim)
        executor.add_node(pilot)
        start = time.monotonic()
        while not sim.result and time.monotonic()-start<40:
            executor.spin_once(timeout_sec=.2)
        print(sim.result)
        executor.shutdown()
        sim.destroy_node()
        pilot.destroy_node()
        rclpy.shutdown()
        if not sim.result or sim.result[0]!='landed':
            raise SystemExit(1)


if __name__=='__main__':
    main()
