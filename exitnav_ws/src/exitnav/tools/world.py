"""Generate the self-contained 3D Gazebo Classic scene from benchmark geometry."""
import xml.etree.ElementTree as ET
from pathlib import Path
from exitnav.core import START, EXITS, load

def put(parent, tag, value=None, **attributes):
    elem = ET.SubElement(parent, tag, **attributes)
    if value is not None:
        elem.text = str(value)
    return elem

def values(v):
    return ' '.join(f'{n:.6g}' for n in v)

sdf = ET.Element('sdf',version='1.6')
world = put(sdf,'world',name='exitnav')
put(world,'gravity','0 0 -9.81')
sun = put(world,'light',name='sun',type='directional')
put(sun,'direction','0.45 0.35 -1')
put(sun,'diffuse','0.92 0.91 0.88 1')
put(sun,'cast_shadows','true')
scene = put(world,'scene')
put(scene,'ambient','0.58 0.61 0.68 1')
put(scene,'background','0.09 0.13 0.19 1')
camera = put(put(world,'gui'),'camera',name='crossing_view')
put(camera,'pose','23 -26 8 0 0.72 2.44')

steel='28394e'
white='e5edf4'
yellow='ffb62e'
cyan='08d3e2'
orange='ff5726'
green='21ec9a'
rubber='101924'

def model(name,x,y,moving=False):
    m = put(world,'model',name=name)
    put(m,'pose',values([x,-y,0,0,0,0]))
    put(m,'static',str(not moving).lower())
    return m,put(m,'link',name='base')

def shape(link,xyz,size,color=None,rot=(0,0,0),sliding=False):
    kind = 'visual' if color else 'collision'
    item = put(link,kind,name=kind+str(len(link)))
    put(item,'pose',values((*xyz,*rot)))
    geo = put(item,'geometry')
    if len(size)==3:
        put(put(geo,'box'),'size',values(size))
    else:
        cyl=put(geo,'cylinder')
        put(cyl,'radius',size[0])
        put(cyl,'length',size[1])
    if color:
        mat=put(item,'material')
        rgb=[int(color[i:i+2],16)/255 for i in (0,2,4)]
        for prop in ('ambient','diffuse'):
            put(mat,prop,values(rgb+[1]))
        if color in (cyan,green,yellow):
            put(mat,'emissive',values([n*0.32 for n in rgb]+[1]))
    elif sliding:
        ode=put(put(put(item,'surface'),'friction'),'ode')
        put(ode,'mu',0)
        put(ode,'mu2',0)

def depot():
    floor=load('maps/random-32-32-10.map')
    _,base=model('floor',15.5,15.5)
    for c in (None,'697888'):
        shape(base,(0,0,-.06),(34,34,.12),c)
    for i in range(-16,17):
        shape(base,(i,0,.001),(.014,32,.002),'536272')
        shape(base,(0,i,.001),(32,.014,.002),'536272')
    for i in range(-10,11):
        for side in (-1,1):
            shape(base,(i*.5,-5.5+side*.58,.004),(.32,.05,.005),yellow)
    for y in range(32):
        for x in range(32):
            if (x,y) in floor:
                continue
            _,rack=model(f'wall_{x}_{y}',x,y)
            shape(rack,(0,0,.85),(1,1,1.7))
            for z in (.09,.89,1.65):
                shape(rack,(0,0,z),(1,1,.1),steel)
                shape(rack,(0,0,z+.035),(1.002,1.002,.032),yellow)
            for u in (-.465,.465):
                for v in (-.465,.465):
                    shape(rack,(u,v,.85),(.07,.07,1.7),steel)
            for j,z in enumerate((.47,1.26)):
                color=('c18a53','a56a41','dfb47a')[(x+y+j)%3]
                shape(rack,(0,0,z),(.84,.84,.63),color)
                shape(rack,(0,0,z),(.1,.85,.64),'ead1a5')
    for i,(x,y) in enumerate(EXITS):
        _,gate=model(f'exit_{i}',x,y)
        shape(gate,(0,0,.007),(1,1,.01),green)
        for s in (-1,1):
            shape(gate,(0,s*.47,1.15) if i>=2 else (s*.47,0,1.15),
                  (.065,.065,2.3),green)
        shape(gate,(0,0,2.3),(.1,1,.12) if i>=2 else (1,.1,.12),green)

def vehicle(name,xy):
    m,b=model(name,*xy,moving=True)
    isbot=name=='robot'
    height=.40 if isbot else .84
    shape(b,(0,0,height/2),(.30,height),sliding=True)
    mass=put(b,'inertial')
    put(mass,'pose',values((0,0,height/2,0,0,0)))
    put(mass,'mass',8)
    inertia=put(mass,'inertia')
    for tag in ('ixx','iyy','izz'):
        put(inertia,tag,.36 if tag=='izz' else 8*(.27+height**2)/12)
    accent=cyan if isbot else orange
    for z,r,h,col in [(.115,.29,.13,rubber),(.205,.295,.08,accent),
                      (.264,.27,.05,white if isbot else steel)]:
        shape(b,(0,0,z),(r,h),col)
    for sx in (-1,1):
        for sy in (-1,1):
            shape(b,(sx*.15,sy*.209,.081),(.08,.04),rubber,(1.5708,0,0))
            shape(b,(sx*.15,sy*.233,.081),(.047,.01),white,(1.5708,0,0))
    if isbot:
        for z,r,h,col in [(.32,.125,.07,steel),(.37,.095,.04,cyan),
                          (.397,.095,.016,rubber)]:
            shape(b,(0,0,z),(r,h),col)
        for s in (-1,1):
            shape(b,(s*.08,-.205,.299),(.075,.04,.02),cyan)
        # The scanner clears the robot shell but intersects the taller cart.
        sensor=ET.fromstring('''<sensor name="lidar" type="ray"><pose>0 0 0.44 0 0 0</pose>
          <always_on>true</always_on><update_rate>20</update_rate><visualize>true</visualize>
          <ray><scan><horizontal><samples>360</samples><resolution>1</resolution>
          <min_angle>0</min_angle><max_angle>6.26573201466</max_angle></horizontal></scan>
          <range><min>0.05</min><max>10</max><resolution>0.001</resolution></range></ray>
          <plugin name="scan" filename="libgazebo_ros_ray_sensor.so"><ros>
          <remapping>~/out:=/scan</remapping></ros><output_type>sensor_msgs/LaserScan</output_type>
          <frame_name>robot_base</frame_name></plugin></sensor>''')
        b.append(sensor)
    else:
        shape(b,(0,0,.54),(.41,.41,.50),orange)
        for z in (.375,.68):
            shape(b,(0,0,z),(.425,.425,.04),white)
        shape(b,(0,0,.805),(.418,.418,.035),steel)
        shape(b,(0,0,.862),(.054,.08),yellow)
    plugin=put(m,'plugin',name=name+'_move',filename='libgazebo_ros_planar_move.so')
    put(put(plugin,'ros'),'namespace','/'+name)
    for tag,value in (('update_rate',100),('publish_rate',30),('odometry_frame','world'),
                      ('robot_base_frame',name+'_base')):
        put(plugin,tag,value)

depot()
vehicle('robot',START)
vehicle('actor',(11,21))
ET.indent(sdf)
Path('worlds/exitnav.world').write_text(ET.tostring(sdf,encoding='unicode')+'\n')
