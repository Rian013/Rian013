"""Render the ROS flight log to raw video for ffmpeg."""
import sys
import numpy as np
import cv2 as c
from roverdeck.core import camera, TAG

cyan=(226,221,67)
amber=(53,161,255)
white=(245,244,227)
gray=(169,151,128)
ink=(27,19,12)


def label(x,y,s,size=.55,color=white,weight=1):
    c.putText(im,s,(x,y),c.FONT_HERSHEY_DUPLEX,size,color,weight,c.LINE_AA)


def pt(x,y,z=0):
    return (round(400+116*(x-cx)-59*y),round(534+24*(x-cx)+54*y-92*z))


def line(a,b,col,w=1):
    c.line(im,a,b,col,w,c.LINE_AA)


def disk(a,r,col):
    c.ellipse(im,a,(r,round(.48*r)),12,0,360,col,-1,c.LINE_AA)


def panel(x,y,z,w,h,col):
    c.fillConvexPoly(im,np.array([pt(x+i*w,y+j*h,z) for i,j in
        [(-1,-1),(1,-1),(1,1),(-1,1)]]),col,c.LINE_AA)


rows=np.loadtxt('results/flight.csv',delimiter=',',skiprows=1)
for i,row in enumerate(rows):
    t,x,y,z,a,b,u,v,dz=row
    cx=a-.46
    blind=4<=t<4.6
    im=np.full((720,1280,3),ink,np.uint8)
    for k in range(-18,22):
        line(pt(k,-15),pt(k,15),(51,40,29))
        line(pt(-12,k),pt(23,k),(51,40,29))
    for k in range(-8,21):
        for j in [-1.95,1.95]:
            line(pt(k,j),pt(k+.56,j),(104,87,61),3)
    for r,s in zip(rows[:i],rows[1:i+1]):
        line(pt(*r[4:6]),pt(*s[4:6]),cyan,3)
    disk(pt(x,y),58,(11,9,6))
    for h in np.arange(.08,.39,.04):
        panel(a,b,h,.78,.64,(99,79,48))
    for m in [-.5,.5]:
        for n in [-.64,.64]:
            line(pt(a+m-.13,b+n,.14),pt(a+m+.13,b+n,.14),(13,11,8),28)
            line(pt(a+m-.08,b+n,.14),pt(a+m+.08,b+n,.14),gray,9)
    panel(a,b,.4,.81,.67,(129,109,77))
    disk(pt(a,b,.41),65,cyan)
    disk(pt(a,b,.42),54,ink)
    panel(a,b,.43,.42,.42,white)
    for row_idx in range(8):
        for col_idx in range(8):
            if TAG[20*row_idx+10,20*col_idx+10]==0:
                panel(a+(col_idx-3.5)*.0775,b+(3.5-row_idx)*.0775,.435,.04,.04,ink)
    h=z+.56
    for k in np.arange(.5,h,.19):
        line(pt(x,y,k),pt(x,y,k+.08),amber,2)
    for m in [-.32,.32]:
        for n in [-.32,.32]:
            tip=pt(x+m,y+n,h)
            line(pt(x,y,h),tip,ink,15)
            line(pt(x,y,h),tip,white,7)
            disk(tip,30,(91,78,63))
            angle=i*1.37*np.sign(m*n)
            q=.22*np.cos(angle)
            w=.22*np.sin(angle)
            line(pt(x+m-q,y+n-w,h),pt(x+m+q,y+n+w,h),white,3)
            disk(tip,7,amber)
    disk(pt(x,y,h),30,ink)
    disk(pt(x,y,h+.06),28,amber)
    disk(pt(x,y,h+.09),13,white)
    im[:86]=ink
    im[:,820:]=(39,29,20)
    label(35,55,'ROVERDECK',1,white,2)
    label(284,54,'ROS 2   /   MOVING PAD LANDING',.54,cyan)
    label(664,54,f'{t:05.2f} s',.75)
    label(850,52,'DOWNWARD CAMERA',.64)
    label(1160,52,'20 Hz',.55,gray)
    im[86:486,850:1250]=camera(row[1:4],row[4:6],blind)
    if blind:
        label(918,276,'TARGET LOST',1,amber,2)
        label(921,317,'Vertical speed   0.00 m/s',.59)
    else:
        for j in [-1,1]:
            line((1050+j*8,286),(1050+j*22,286),amber,2)
            line((1050,286+j*8),(1050,286+j*22),amber,2)
    mode='TOUCHDOWN' if z==0 else 'HOLD' if blind else 'DESCEND' if dz<0 else 'TRACK'
    label(850,541,mode,.91,amber if blind else cyan,2)
    for j,(name,value) in enumerate([('Height',z),('Center error',np.hypot(x-a,y-b)),('Rover travel',a)]):
        label(850,590+44*j,name,.61,gray)
        label(1120,590+44*j,f'{value:.2f} m',.68)
    im[653:,:820]=ink
    label(33,693,'SIMULATION    /    ROS 2 FLIGHT LOG',.53,gray)
    label(510,693,'Landing tolerance   0.15 m',.54,white)
    if i==40:
        c.imwrite('results/preview.jpg',im)
    for _ in range(35 if z==0 else 1):
        sys.stdout.buffer.write(im.tobytes())
