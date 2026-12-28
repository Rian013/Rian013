"""Step a kinematic Gazebo rig and control from its rendered camera."""
import time
import cv2
import numpy as np
import rclpy
from gazebo_msgs.srv import SetEntityState
from sensor_msgs.msg import Image
from rclpy.qos import qos_profile_sensor_data
from roverdeck.core import World, Pilot


def until(done):
    deadline = time.monotonic()+8
    while not done():
        if time.monotonic()>deadline:
            raise TimeoutError('Check /gazebo/set_entity_state and /deckcam/image_raw')
        rclpy.spin_once(node,timeout_sec=.1)


def move(name,x,y,z):
    req = SetEntityState.Request()
    req.state.name = name
    pose = req.state.pose
    pose.orientation.w = 1.
    pose.position.x, pose.position.y, pose.position.z = float(y),float(-x),float(z)
    future = service.call_async(req)
    until(future.done)
    if not future.result().success:
        raise RuntimeError(name)


rclpy.init()
node = rclpy.create_node('gazebo_deck')
service = node.create_client(SetEntityState,'/gazebo/set_entity_state')
if not service.wait_for_service(timeout_sec=30):
    raise TimeoutError('Gazebo state plugin unavailable')
frames = []
node.create_subscription(Image,'/deckcam/image_raw',frames.append,qos_profile_sensor_data)
world, pilot = World(), Pilot()
while True:
    t,_,pos,deck = world.sense()
    move('rover',*deck,0.)
    move('quad',*pos[:2],pos[2]+.4)
    frames.clear()
    until(lambda: len(frames)>=3)
    msg = frames[-1]
    frame = np.frombuffer(msg.data,np.uint8).reshape(400,400,3)
    if msg.encoding == 'rgb8':
        frame = cv2.cvtColor(frame,cv2.COLOR_RGB2BGR)
    if 4<=t<4.6:
        frame = np.zeros_like(frame)
    if world.i%40==0:
        cv2.imwrite(f'gazebo-{world.i}.jpg',frame)
    cmd = pilot.step(t,frame,world.measurement(pos))
    result = world.advance(cmd)
    if result:
        print(result)
        move('quad',*world.pos[:2],world.pos[2]+.4)
        move('rover',*world.sense()[3],0.)
        break
node.destroy_node()
rclpy.shutdown()
raise SystemExit(int(result[0]!='landed'))
