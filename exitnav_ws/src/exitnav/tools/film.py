"""Render the SDF geometry and checked escort trace with a moving 3D camera."""
import os
os.environ.setdefault('EGL_PLATFORM','surfaceless')
import math
import json
import sys
import xml.etree.ElementTree as ET
from pathlib import Path
from functools import lru_cache
import numpy as np
import open3d as o
from PIL import Image,ImageDraw,ImageFont
from exitnav.core import EXITS,load
from exitnav.escort import verify
from exitnav.sim import MAP

frames=json.loads(Path('results/escort.json').read_text())
floor=load(MAP)
verify(frames,floor)
W,H=992,720
O=o.visualization.rendering
renderer=O.OffscreenRenderer(W,H)
scene=renderer.scene
scene.set_background([.032,.055,.086,1])
scene.set_lighting(O.Open3DScene.LightingProfile.MED_SHADOWS,[-.55,.5,-1.])
scene.scene.set_indirect_light_intensity(22000)
scene.scene.set_sun_light([-.55,.5,-1],[1.,.95,.88],62000)
mat=O.MaterialRecord()
mat.shader='defaultLit'
mat.base_roughness=.72
T=o.geometry.TriangleMesh
models={}

def transform(xyz=(0,0,0),rpy=(0,0,0)):
    m=np.eye(4)
    m[:3,:3]=o.geometry.get_rotation_matrix_from_zyx(np.array(rpy[::-1],float))
    m[:3,3]=xyz
    return m

def rotation(pivot,angle):
    return transform(pivot,(angle,0,0))@transform(-np.array(pivot))

def add(name,m):
    m.compute_vertex_normals()
    scene.add_geometry(name,m,mat,False)

def vals(s):
    return [float(v) for v in s.split()]

static=T()
for model in ET.parse('worlds/exitnav.world').findall('.//model'):
    name=model.get('name')
    origin=vals(model.findtext('pose'))[:3]
    moving=name in ('robot','actor') or name.startswith('person')
    if not moving and abs(origin[0]-16)>10:
        continue
    groups={}
    for v in model.findall('./link/visual'):
        geom=v.find('geometry')
        if geom.find('box') is not None:
            size=vals(geom.findtext('box/size'))
            m=T.create_box(*size).translate(-np.array(size)/2)
        elif geom.find('cylinder') is not None:
            m=T.create_cylinder(float(geom.findtext('cylinder/radius')),
                                float(geom.findtext('cylinder/length')),resolution=20,split=1)
        else:
            m=T.create_sphere(float(geom.findtext('sphere/radius')),resolution=9)
        xyz=vals(v.findtext('pose'))
        m.transform(transform(xyz[:3],xyz[3:]))
        rgb=np.array(vals(v.findtext('material/diffuse'))[:3])
        m.paint_uniform_color(rgb**1.85)
        if moving:
            group=v.get('name').split('_')[0] if name.startswith('person') else 'body'
            groups.setdefault(group,T())
            groups[group]+=m
        else:
            # Cut away foreground racks in the replay so the group stays visible.
            if name.startswith("wall_") and 13 <= origin[0] <= 15 and origin[1]<-14:
                m.transform(np.diag([1.,1.,.19,1.]))
            if name=="floor" and len(size)==3 and size[0]>40:
                m.transform(np.diag([1.5,1.5,1.,1.]))
            static+=m.translate(origin)
    if moving:
        models[name]=list(groups)
        for group,mesh in groups.items():
            add(name+group,mesh)
add('depot',static)

def marker(name,color):
    m=T.create_torus(torus_radius=.395,tube_radius=.032,radial_resolution=32,tubular_resolution=6)
    m.paint_uniform_color(color)
    add(name,m)

marker('guide',[.01,1.,.85])
marker('risk',[1.,.12,.01])
for i in range(18):
    m=T.create_cylinder(.061,.018,resolution=10,split=1)
    add('plan'+str(i),m.paint_uniform_color([.025,.91,1.]))

def pose(name,p,t,yaw):
    x,y=p
    base=transform([x,-y,0],(0,0,yaw))
    for group in models[name]:
        m=base
        if group!='body':
            s=1 if group.endswith('l') else -1
            swing=.47*s*math.sin(2*math.pi*t*.85)
            if group.startswith(('thigh','shin')):
                m=m@rotation([0,0,.86],-swing)
                if group.startswith('shin'):
                    m=m@rotation([0,0,.48],-.55*max(0,s*math.cos(2*math.pi*t*.85)))
            else:
                m=m@rotation([0,0,1.32],swing)
        scene.set_geometry_transform(name+group,m)

@lru_cache(None)
def font(n,b=True):
    return ImageFont.truetype('DejaVuSans'+('-Bold' if b else '')+'.ttf',n)

mint='#55f5d1'
orange='#ff9556'
navy='#0b1929'
textcolor='#f1f6fd'
gray='#a2b6cb'

def render(t):
    k=int(min(t,21))
    dt=min(t-k,1.)
    f,g=frames[k:k+2]
    group=(1-dt)*np.array(f['group'])+dt*np.array(g['group'])
    cart=(1-dt)*np.array(f['cart'])+dt*np.array(g['cart'])
    pose('robot',group[0],t,0)
    pose('actor',cart,t,0)
    for i,p in enumerate(group[1:],1):
        dx,dy=np.subtract(g['group'][i],f['group'][i])
        pose('person'+str(i),p,t,math.atan2(dx,dy))
    for name,p in [('guide',group[0]),('risk',cart)]:
        scene.set_geometry_transform(name,transform((p[0],-p[1],.025)))
    planned=f['route'][1:]
    for i in range(18):
        x,y=planned[i] if i<len(planned) else (0,0)
        scene.set_geometry_transform('plan'+str(i),transform((x,-y,.023 if i<len(planned) else -5)))
    focus=np.mean(group,axis=0)
    target=np.array([focus[0],-focus[1]-.64,.55])
    eye=target+np.array([-5.65,-3.25,8.15])
    renderer.setup_camera(43.,target,eye,np.array([0.,0.,1.]),.1,80.)
    rgb=np.asarray(renderer.render_to_image())
    image=Image.new('RGB',(1280,720),navy)
    image.paste(Image.fromarray(rgb),(0,0))
    d=ImageDraw.Draw(image)
    def txt(x,y,s,n,col=textcolor,b=True):
        d.text((x,y),s,font=font(n,b),fill=col)
    def project(p,z):
        a=scene.camera.get_projection_matrix()@scene.camera.get_view_matrix()@np.array([p[0],-p[1],z,1])
        return round(W*(1+a[0]/a[3])/2),round(H*(1-a[1]/a[3])/2)
    def tag(p,z,s,color,ox,oy):
        u,v=project(p,z)
        w=round(d.textlength(s,font=font(15)))+20
        a,b=u+ox,v+oy
        if not (0<u<W and 0<v<H):
            return
        a=max(8,min(a,W-w-8))
        b=max(8,min(b,H-44))
        d.line((u,v,a+w//2,b+15),fill=navy,width=4)
        d.line((u,v,a+w//2,b+15),fill=color,width=2)
        d.ellipse((u-4,v-4,u+4,v+4),fill=color,outline=navy)
        d.rounded_rectangle((a,b,a+w,b+30),6,fill=navy,outline=color,width=1)
        txt(a+10,b+5,s,15,color)
    if t>11 and t<20:
        tag([16,31],2.3,'SOUTH EXIT',mint,35,-55)
    if t<9 and cart[0] < 19.8:
        tag(cart,.89,'MOVING CART',orange,46,-53)
    tag(group[2],1.77,'EVACUEES','#ffe17b',-123,-79)
    tag(group[0],.46,'GUIDE ROBOT',mint,-181,42)
    d.rounded_rectangle((20,18,213,57),7,fill=navy)
    txt(33,26,'3D REPLAY',17,mint)
    txt(144,26,f'{t:04.1f} s',16)
    txt(1015,23,'ExitNav',37)
    txt(1018,79,'EVACUATION DRILL',15,mint)
    d.line((1018,114,1254,114),fill='#2a4459')
    txt(1018,136,'People outside',17,gray,False)
    count=sum(1 for p in group[1:] if p[1]>31.5)
    txt(1016,155,f'{count} / 4',46,mint)
    txt(1018,230,'Selected exit',16,gray,False)
    txt(1018,257,'South',23)
    txt(1018,309,'Floor plan',16,gray,False)
    def dot(p,r,col):
        x,y=1026+p[0]*7,344+p[1]*7
        d.ellipse((x-r,y-r,x+r,y+r),fill=col)
    d.rectangle((1022,340,1247,566),fill='#142a3d')
    for x in range(32):
        for y in range(32):
            if (x,y) not in floor:
                d.rectangle((1023+7*x,341+7*y,1028+7*x,346+7*y),fill='#546980')
    for p in EXITS:
        dot(p,5,mint)
    for p in planned:
        dot(p,1,mint)
    for p in group[1:]:
        dot(p,3,'#ffe17b')
    dot(group[0],4,mint)
    dot(cart,4,orange)
    txt(1017,608,'GUIDE STATUS',14,gray)
    status=('Group clear' if count==4 else 'Clearing exit' if t>=17 else
            'Passing behind' if 5<=t<8 else 'Detouring' if 4<=t<5 else 'Leading group')
    txt(1016,636,status,22,mint)
    d.rounded_rectangle((1017,688,1251,693),2,fill='#2d4355')
    d.rounded_rectangle((1017,688,1018+int(233*t/22),693),2,fill=mint)
    return image

if __name__=='__main__':
    if len(sys.argv)>1:
        for t in sys.argv[1:]:
            render(float(t)).save('/tmp/scene'+t+'.png')
    else:
        import subprocess
        fps=12
        proc=subprocess.Popen(['ffmpeg','-loglevel','error','-y','-f','rawvideo','-pix_fmt',
                'rgb24','-s','1280x720','-r',str(fps),'-i','-','-an','-c:v','libx264','-crf',
                '18','-preset','fast','-pix_fmt','yuv420p','-movflags','+faststart',
                'results/evacuation.mp4'],stdin=subprocess.PIPE)
        for i in range(22*fps+1):
            image=render(i/fps)
            if i==5*fps:
                image.save('results/evacuation.jpg',quality=94)
            proc.stdin.write(image.tobytes())
        for i in range(fps*2):
            proc.stdin.write(image.tobytes())
        proc.stdin.close()
        if proc.wait():
            raise SystemExit('encoding failed')
