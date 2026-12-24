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


def spin(cls):
    rclpy.init()
    node = cls()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.vel.publish(Twist())
        node.destroy_node()
        rclpy.try_shutdown()


def main():
    spin(Navigator)


def crossing():
    spin(Crossing)
