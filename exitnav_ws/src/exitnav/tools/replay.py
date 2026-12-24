"""Render the actual predictive trace, with a magnified view of the crossing."""
from PIL import Image, ImageDraw, ImageFont
from exitnav.core import load, EXITS
import json
from pathlib import Path

floor = load('maps/random-32-32-10.map')
trace = json.loads(Path('results/predictive.json').read_text())
navy,white,mint,orange = '#081421','#eff7ff','#56efd2','#ff9668'
frames = []


def frame(i):
    im = Image.new('RGB',(1120,640),navy)
    draw = ImageDraw.Draw(im)
    def text(x,y,s,size,color=white):
        f = ImageFont.truetype('DejaVuSans-Bold.ttf',size)
        draw.text((x,y),s,font=f,fill=color)
    row = trace[i]
    text(33,18,'ExitNav',34)
    text(213,31,'MULTI-EXIT A*     /     LIDAR REPLAY',16,'#91aec5')
    text(943,27,f'T + {i:02d} s',23,mint)
    def grid(x0,y0,xmin,ymin,n,step):
        def xy(p):
            return x0+(p[0]-xmin+.5)*step,y0+(p[1]-ymin+.5)*step
        def inside(p):
            return xmin<=p[0]<xmin+n and ymin<=p[1]<ymin+n
        def dot(p,r,c,width=0):
            x,y = xy(p)
            draw.ellipse((x-r,y-r,x+r,y+r),fill=None if width else c,outline=c,width=width or 1)
        for x in range(xmin,xmin+n):
            for y in range(ymin,ymin+n):
                u,v = xy((x,y))
                r = (step-2)/2
                color = '#425c75' if (x,y) not in floor else '#142940'
                if (x,y) in EXITS:
                    color = mint
                draw.rectangle((u-r,v-r,u+r,v+r),color)
        for path,c,w in [(row['plan'],'#3f95ec',3),
                         ([e['robot'] for e in trace[:i+1]],mint,4)]:
            pts = [xy(p) for p in path if inside(p)]
            if len(pts)>1:
                draw.line(pts,c,w)
        for p in row['prediction'][1:]:
            if inside(p):
                dot(p,4,orange,2)
        if inside(row['obstacle']):
            dot(row['obstacle'],step*.32,orange)
        if inside(row['robot']):
            dot(row['robot'],step*.36,mint)
            dot(row['robot'],step*.44,white,2)
    grid(32,86,0,0,32,16)
    grid(626,116,11,15,11,36)
    text(626,83,'CROSSING   /   MAGNIFIED',15,'#91aec5')
    label = ('SOUTH EXIT REACHED' if i==len(trace)-1 else
             'DETOUR LEFT' if i==4 else 'NO RETURN' if not row['detection'] else
             'TRACKING' if i<8 else 'TO SOUTH EXIT')
    text(626,533,label,23,mint)
    text(626,575,'Planned route',15,'#68b6ff')
    text(783,575,'Mover + forecast',15,orange)
    text(33,607,'Robot trail and exits',15,mint)
    text(355,607,'32 x 32   /   1 m cells',14,'#93abc4')
    return im


for i in range(len(trace)):
    frames.append(frame(i))
frames[4].save('results/crossing.png')
frames[0].save('results/replay.gif',save_all=True,append_images=frames[1:],
               duration=[440 if i not in (4,5,len(trace)-1) else 1400 for i in range(len(trace))],
               loop=0,disposal=2)
