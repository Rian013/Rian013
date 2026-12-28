"""Generate an asset-free Gazebo Classic camera rig and tagged rover."""
from roverdeck.vision import TAG

navy = '0.07 0.13 0.2'
orange = '1 0.44 0.08'
white = '1 1 1'
black = '0.015 0.015 0.015'


def part(x,y,z,shape,color,roll=0):
    return f"""<visual name="v{x}_{y}_{z}">
    <pose>{x} {y} {z} {roll} 0 0</pose><geometry>{shape}</geometry>
    <material><ambient>{color} 1</ambient><diffuse>{color} 1</diffuse>
    <emissive>{color} 1</emissive></material></visual>"""


def box(x,y,z,size,color):
    return part(x,y,z,f'<box><size>{size}</size></box>',color)


def cylinder(r,h):
    return f'<cylinder><radius>{r}</radius><length>{h}</length></cylinder>'


rover = box(0,0,.24,'1.34 1.62 .30',navy) + box(0,0,.395,'.92 .92 .01',white)
for i in range(8):
    for j in range(8):
        if not TAG[20*i+10,20*j+10]:
            rover += box((3.5-i)*.0775,(3.5-j)*.0775,.401,'.0776 .0776 .002',black)
drone = box(0,0,.12,'.32 .38 .14',orange)
for i in (-1,1):
    drone += box(.21*i,0,.12,'.04 .68 .04',navy)
    drone += box(0,.12*i,.12,'.46 .04 .04',navy)
    for j in (-1,1):
        rover += part(.68*i,.48*j,.18,cylinder(.18,.12),black,1.570796)
        drone += part(.21*i,.32*j,.16,cylinder(.18,.025),navy)

print(f"""<sdf version="1.6"><world name="default">
<scene><ambient>.5 .5 .5 1</ambient><shadows>false</shadows></scene>
<plugin name="state" filename="libgazebo_ros_state.so"><ros><namespace>/gazebo</namespace></ros></plugin>
<model name="floor"><static>true</static><link name="base">
{box(0,0,-.05,'60 60 .1','0.17 0.21 0.26')}</link></model>
<model name="rover"><link name="base"><gravity>false</gravity>{rover}</link></model>
<model name="quad"><pose>-.95 1.55 4.6 0 0 0</pose><link name="body">
<gravity>false</gravity>{drone}
<sensor name="down" type="camera"><pose>0 0 .85 0 1.570796327 0</pose>
<always_on>true</always_on><update_rate>30</update_rate>
<camera><horizontal_fov>1.240499</horizontal_fov>
<image><width>400</width><height>400</height><format>R8G8B8</format></image>
<clip><near>.80</near><far>50</far></clip></camera>
<plugin name="cam" filename="libgazebo_ros_camera.so"><camera_name>deckcam</camera_name>
<frame_name>down</frame_name></plugin></sensor></link></model>
</world></sdf>""")
