"""Build a self-contained Gazebo Classic world from the source map."""
from pathlib import Path
from exitnav.core import START, EXITS, load

floor = load('maps/random-32-32-10.map')
parts = ['''<sdf version="1.6"><world name="exitnav">
<gravity>0 0 -9.81</gravity>
<light name="sun" type="directional"><direction>0.2 0.2 -1</direction></light>
<scene><ambient>0.65 0.65 0.65 1</ambient></scene>
<gui><camera name="top"><pose>15.5 -15.5 44 0 1.57 0</pose></camera></gui>''']


def add(name,xy,shape,color,z,physical=True,mobile=False):
    x,y = xy
    geometry = '<geometry>'+shape+'</geometry>'
    parts.append(f'<model name="{name}"><pose>{x} {-y} {z} 0 0 0</pose>')
    if not mobile:
        parts.append('<static>true</static>')
    parts.append('<link name="base">')
    if physical:
        parts.append(f'<collision name="body">{geometry}</collision>')
    parts.append(f'<visual name="v">{geometry}<material><diffuse>{color} 1</diffuse></material></visual>')
    if mobile:
        parts.append('''<inertial><mass>1</mass><inertia><ixx>0.04</ixx><iyy>0.04</iyy>
        <izz>0.045</izz></inertia></inertial>''')
    if name=='robot':
        parts.append('''<sensor name="lidar" type="ray"><pose>0 0 0.24 0 0 0</pose>
        <always_on>true</always_on><update_rate>20</update_rate>
        <ray><scan><horizontal><samples>360</samples><resolution>1</resolution>
        <min_angle>0</min_angle><max_angle>6.26573201466</max_angle></horizontal></scan>
        <range><min>0.05</min><max>10</max><resolution>0.001</resolution></range></ray>
        <plugin name="scan" filename="libgazebo_ros_ray_sensor.so"><ros>
        <remapping>~/out:=/scan</remapping></ros><output_type>sensor_msgs/LaserScan</output_type>
        <frame_name>robot_base</frame_name></plugin></sensor>''')
    parts.append('</link>')
    if mobile:
        parts.append(f'''<plugin name="{name}_move" filename="libgazebo_ros_planar_move.so">
        <ros><namespace>/{name}</namespace></ros><update_rate>100</update_rate>
        <publish_rate>30</publish_rate><odometry_frame>world</odometry_frame>
        <robot_base_frame>{name}_base</robot_base_frame></plugin>''')
    parts.append('</model>')


add('floor',(15.5,15.5),'<box><size>34 34 0.1</size></box>','0.23 0.29 0.38',-.05)
for y in range(32):
    for x in range(32):
        if (x,y) not in floor:
            add(f'wall_{x}_{y}',(x,y),'<box><size>1 1 1</size></box>','0.6 0.65 0.72',.5)
for i,p in enumerate(EXITS):
    add(f'exit_{i}',p,'<box><size>1 1 0.01</size></box>','0.1 1 0.5',.006,False)
for name,p,color,h in [('robot',START,'0 0.7 1',.4),('actor',(11,21),'1 0.2 0.1',.8)]:
    add(name,p,f'<cylinder><radius>0.3</radius><length>{h}</length></cylinder>',color,h/2,True,True)
Path('worlds/exitnav.world').write_text('\n'.join(parts+['</world></sdf>']))
