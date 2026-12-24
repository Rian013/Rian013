"""Check live Gazebo motion using observer-only ROS subscriptions."""
import json
import math
import time
import rclpy
from nav_msgs.msg import Odometry, Path
from sensor_msgs.msg import LaserScan
from rclpy.qos import qos_profile_sensor_data

def main():
    rclpy.init()
    node = rclpy.create_node('exitnav_observer')
    data = {}
    for kind,topic in ((Odometry,'/robot/odom'),(Odometry,'/actor/odom'),
                       (Path,'/exitnav/plan'),(LaserScan,'/scan')):
        node.create_subscription(kind,topic,lambda msg,k=topic:data.update({k:msg}),
                                 qos_profile_sensor_data)
    for i in range(1,5):
        node.create_subscription(Odometry,f'/person{i}/odom',
                                 lambda msg,k=i:data.update({k:msg}),qos_profile_sensor_data)
    deadline=time.monotonic()+105
    trace=[]
    closest=100.
    try:
        while time.monotonic()<deadline:
            rclpy.spin_once(node,timeout_sec=.25)
            if len(data)<8:
                continue
            a,b=[data[t].pose.pose.position for t in ('/robot/odom','/actor/odom')]
            scan=data['/scan']
            if len(scan.ranges)!=360 or not any(math.isfinite(r) for r in scan.ranges):
                continue
            stamp=scan.header.stamp
            t=stamp.sec+stamp.nanosec*1e-9
            if trace and t<=trace[-1][0]:
                continue
            people=[data[i].pose.pose.position for i in range(1,5)]
            bodies=[a]+people
            closest=min(closest,*(math.hypot(p.x-b.x,p.y-b.y) for p in bodies))
            if any(math.hypot(p.x-q.x,p.y-q.y)<.54 for i,p in enumerate(bodies) for q in bodies[i+1:]):
                raise RuntimeError('Group spacing violation')
            trace.append((t,a.x,a.y,b.x,b.y,len(data['/exitnav/plan'].poses),[(p.x,p.y) for p in people]))
            if len(trace)%40==1:
                print('sample:',trace[-1],flush=True)
            if all(max(p.x,-p.y)>31.5 or min(p.x,-p.y)<-.5 for p in bodies):
                print('All four followers outside at',t,'closest approach',closest,flush=True)
                if not (len(trace)>30 and max(r[3] for r in trace)-min(r[3] for r in trace)>2
                        and max(r[5] for r in trace)>1 and closest>.605):
                    raise RuntimeError('Insufficient motion, path data or clearance')
                print('Arrived. Minimum sampled center separation:',closest)
                return
        raise RuntimeError(f'No validated arrival. Received {list(data)} and {len(trace)} frames.')
    finally:
        with open('gazebo_trace.json','w') as output:
            json.dump(trace,output)
        node.destroy_node()
        rclpy.shutdown()

if __name__=='__main__':
    main()
