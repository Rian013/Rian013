"""Check actual px4_msgs on an isolated ROS graph, including stale input."""
import time
import rclpy
from geometry_msgs.msg import TwistStamped
from px4_msgs.msg import TrajectorySetpoint, OffboardControlMode
from math import isnan

rclpy.init()
node = rclpy.create_node('verify_translation')
pub = node.create_publisher(TwistStamped,'/roverdeck/cmd',5)
commands, heartbeats = [], []
node.create_subscription(TrajectorySetpoint,'/roverdeck/px4/trajectory_setpoint',commands.append,5)
node.create_subscription(OffboardControlMode,'/roverdeck/px4/offboard_control_mode',heartbeats.append,5)
sample = TwistStamped()
v = sample.twist.linear
v.x,v.y,v.z = .4,-.7,-.52
start = time.monotonic()
while time.monotonic()-start<10 and min(len(commands),len(heartbeats))<5:
    pub.publish(sample)
    rclpy.spin_once(node,timeout_sec=.04)
assert len(commands)>=5 and len(heartbeats)>=5
assert all(m.velocity and not m.position for m in heartbeats)
for m in commands:
    assert all(abs(x-y)<1e-5 for x,y in zip(m.velocity,[-.7,.4,.52]))
    assert all(map(isnan, m.position))
stop = time.monotonic()
while time.monotonic()-stop<.5:
    rclpy.spin_once(node,timeout_sec=.05)
before = len(commands),len(heartbeats)
while time.monotonic()-stop<1:
    rclpy.spin_once(node,timeout_sec=.05)
assert before==(len(commands),len(heartbeats))
print('PX4 message conversion and stale-input checks passed')
node.destroy_node()
rclpy.shutdown()
