"""ROS 2 Gazebo Classic adapter. Grid y increases opposite Gazebo world y."""
import math
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry, Path as Route
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Int32MultiArray
from .escort import PEOPLE, extend
from .core import astar, detect, EXITS, load, Track


def pose_of(odom):
    p = odom.pose.pose
    q = p.orientation
    return p.position.x, -p.position.y, math.atan2(
        2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))


def command(pose, target):
    cmd = Twist()
    if target is not None:
        x,y,yaw = pose
        dx,dy = target[0]-x,y-target[1]
        scale = min(1., 5*math.hypot(dx,dy))/max(math.hypot(dx,dy),1e-9)
        cmd.linear.x = float((dx*math.cos(yaw)+dy*math.sin(yaw))*scale)
        cmd.linear.y = float((-dx*math.sin(yaw)+dy*math.cos(yaw))*scale)
    return cmd


class Navigator(Node):
    def __init__(self):
        super().__init__('exitnav')
        self.floor = load(Path(get_package_share_directory('exitnav')) /
                          'maps/random-32-32-10.map')
        self.track = Track()
        self.pose = self.scan = self.target = None
        self.odom_time = self.scan_time = self.next_plan = 0.
        self.release_goal = None
        self.goals = EXITS
        self.vel = self.create_publisher(Twist,'/robot/cmd_vel',1)
        self.path = self.create_publisher(Route,'/exitnav/plan',1)
        self.create_subscription(Odometry,'/robot/odom',self.odom,5)
        self.create_subscription(LaserScan,'/scan',self.lidar,qos_profile_sensor_data)
        self.create_subscription(Int32MultiArray,'/exitnav/closed',self.closed,5)
        self.create_timer(0.05,self.tick)

    def now(self):
        return self.get_clock().now().nanoseconds*1e-9

    def odom(self,msg):
        self.pose = pose_of(msg)
        self.odom_time = self.now()

    def lidar(self,msg):
        self.scan = msg
        self.scan_time = self.now()

    def closed(self,msg):
        self.goals = tuple(p for i,p in enumerate(EXITS) if i not in msg.data)
        self.next_plan = 0.

    def tick(self):
        now = self.now()
        if (self.scan is None or self.pose is None or
                now-min(self.scan_time,self.odom_time)>0.35 or not self.goals):
            self.vel.publish(Twist())
            return
        x,y,_ = self.pose
        if self.target and math.dist((x,y), self.target)<0.055:
            self.target = None
        scan = self.scan
        hit = detect(self.floor,self.pose,scan.ranges,scan.angle_min,
                     scan.angle_increment,scan.range_max)
        if self.target is None and now>=self.next_plan:
            cell = (round(x),round(y))
            if cell in self.goals:
                self.release_goal = cell
            if getattr(self,'release_goal',None):
                end = extend(self.release_goal,PEOPLE+1)
                self.vel.publish(command(self.pose,end) if math.dist((x,y),end)>.04 else Twist())
                return
            pred = self.track.update(hit,now)
            plan = astar(self.floor,(round(x),round(y)),self.goals,pred)
            route = Route()
            route.header.frame_id = 'world'
            route.header.stamp = self.get_clock().now().to_msg()
            for px,py in plan:
                waypoint = PoseStamped()
                waypoint.header = route.header
                waypoint.pose.position.x = float(px)
                waypoint.pose.position.y = float(-py)
                waypoint.pose.orientation.w = 1.
                route.poses.append(waypoint)
            self.path.publish(route)
            self.target = plan[1] if len(plan)>1 and plan[1]!=plan[0] else None
            self.next_plan = now+1.
        # Waiting at a waypoint alone misses crossings that develop in motion.
        # Yield while the cart is in the approach zone ahead of the vehicle.
        if self.target and hit:
            delta = (hit[0]-x,hit[1]-y)
            segment = (self.target[0]-x,self.target[1]-y)
            toward = sum(a*b for a,b in zip(delta,segment))
            if toward>0 and math.hypot(*delta)<1.85:
                self.vel.publish(Twist())
                return
        if hit and math.dist((x,y),hit)<0.72:
            self.vel.publish(Twist())
        else:
            self.vel.publish(command(self.pose,self.target))


class Crossing(Node):
    """Separate fixture driver. Only this node receives actor odometry."""
    def __init__(self):
        super().__init__('crossing')
        self.sign = 1.
        self.vel = self.create_publisher(Twist,'/actor/cmd_vel',1)
        self.create_subscription(Odometry,'/actor/odom',self.move,5)

    def move(self,msg):
        x = msg.pose.pose.position.x
        if x>=21:
            self.sign = -1.
        elif x<=11:
            self.sign = 1.
        cmd = Twist()
        cmd.linear.x = self.sign
        self.vel.publish(cmd)


class Escort(Node):
    """Follow a sampled leader trail at one-metre arc-length intervals."""
    def __init__(self):
        super().__init__('escort')
        self.poses = {}
        self.outputs = {}
        self.distance = 0.
        self.trail = [(-float(i), (16.,16.-i)) for i in range(PEOPLE, -1,-1)]
        self.last = -10.
        self.create_subscription(Odometry,'/robot/odom',self.follow,5)
        for i in range(1,PEOPLE+1):
            self.outputs[i]=self.create_publisher(Twist,f'/person{i}/cmd_vel',1)
            self.create_subscription(Odometry,f'/person{i}/odom',
                                     lambda m,k=i:self.poses.update({k:pose_of(m)}),5)
        self.create_timer(.04,self.tick)

    def follow(self,msg):
        point = pose_of(msg)[:2]
        ds=math.dist(point,self.trail[-1][1])
        if ds>.012:
            self.distance+=ds
            self.trail.append((self.distance,point))
        self.last=self.get_clock().now().nanoseconds*1e-9

    def tick(self):
        fresh=self.get_clock().now().nanoseconds*1e-9-self.last<.35
        for i,out in self.outputs.items():
            if not fresh or i not in self.poses:
                out.publish(Twist())
                continue
            s=self.distance-i
            # Interpolate even on the initial one-metre trail segments.
            a,p=self.trail[0]
            goal=p
            for b,q in self.trail[1:]:
                if s<=b:
                    u=max(0.,min(1.,(s-a)/(b-a)))
                    goal=tuple(v+u*(w-v) for v,w in zip(p,q))
                    break
                a,p=b,q
            ahead=self.trail[-1][1] if i==1 else self.poses.get(i-1,())[:2]
            if not ahead or math.dist(self.poses[i][:2],ahead)<.68:
                out.publish(Twist())
            else:
                out.publish(command(self.poses[i],goal))


def spin(cls):
    rclpy.init()
    node = cls()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok() and hasattr(node,"vel"):
            node.vel.publish(Twist())
        node.destroy_node()
        rclpy.try_shutdown()


def main():
    spin(Navigator)


def crossing():
    spin(Crossing)


def escort():
    spin(Escort)
