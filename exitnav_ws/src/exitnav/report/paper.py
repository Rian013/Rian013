"""Typeset the fixed experimental report with ReportLab. Run from the package root."""
from reportlab.pdfgen.canvas import Canvas
from reportlab.lib.utils import simpleSplit
from reportlab.lib.colors import HexColor
import csv
from statistics import mean
from pathlib import Path

rows = list(csv.DictReader(open('results/trials.csv')))
groups = [rows[i:i+3] for i in range(0,len(rows),3)]
assert len(groups)==120
common = [g for g in groups if all(r['arrival'] for r in g)]
assert len(common)==110
c = Canvas('report/ExitNav.pdf',pagesize=(612,792))
c.setTitle('Multi-Exit Robot Navigation With LiDAR-Guided Space-Time A*')
c.setAuthor('Rian Archie Fernandes')
W = 250
T = 'Times-Roman'
B = 'Times-Bold'
I = 'Times-Italic'


def center(x,y,s,n=10,font=T):
    c.setFont(font,n)
    c.drawCentredString(x,y,s)


def column(i,top):
    global x,y
    x,y = 48+i*266,top


def paragraph(s,font=T,n=10):
    global y
    lines = simpleSplit(s,font,n,W)
    for i,line in enumerate(lines):
        text = c.beginText(x,y)
        text.setFont(font,n)
        if i+1<len(lines) and ' ' in line:
            text.setWordSpace((W-c.stringWidth(line,font,n))/line.count(' '))
        text.textLine(line)
        c.drawText(text)
        y -= n+1.7
    y -= 5


def heading(s):
    global y
    y-=7
    center(x+125,y,s,10.2)
    y-=16


def sub(s):
    global y
    y-=4
    c.setFont(I,10)
    c.drawString(x,y,s)
    y-=15


def equation(s,num):
    global y
    center(x+115,y-3,s,10.6,I)
    center(x+241,y-3,'('+str(num)+')')
    y-=21


def table(title,headers,values,widths):
    global y
    center(x+125,y,title,9.3)
    y-=15
    for i,row in enumerate([headers]+values):
        if i<2:
            c.line(x,y+10,x+W,y+10)
        u = x
        for w,s in zip(widths,row):
            center(u+w/2,y,str(s),8.7,B if not i else T)
            u+=w
        y-=13
    c.line(x,y+8,x+W,y+8)
    y-=7


def end():
    print('page',c.getPageNumber(),'column',x,'bottom',round(y))
    assert y>33


def footer():
    center(306,24,str(c.getPageNumber()),9)
    c.showPage()


center(306,733,'Multi-Exit Robot Navigation With',23)
center(306,706,'LiDAR-Guided Space-Time A*',23)
center(306,676,'Rian Archie Fernandes',12)
center(306,660,'Independent Robotics Project  |  Boston, MA, USA',10,I)
column(0,629)
paragraph('Abstract—A mobile robot approaching a crossing must choose both an exit and a time to traverse the intersection. This study compares three planning policies on a public grid with four exits and one moving disk. Across 120 matched headless scenarios per policy, static planning recorded ten contacts, a snapshot policy recorded eight, and predictive planning recorded none. On 110 cases completed by all policies, prediction added 0.22 s to the mean static arrival time. An independent shortest-path check agreed at all 922 open cells. These measurements describe a synchronous simulator. Gazebo execution remains unverified.',B,9.3)
paragraph('Index Terms—Mobile robots, LiDAR, path planning, heuristic search, obstacle prediction.',I,9.5)
heading('I. INTRODUCTION')
paragraph('The shortest route to an exit may take a robot into a crossing exactly as another object reaches it. An obstacle observed beside the route may therefore matter more than a stationary object on a distant section. ExitNav asks whether the estimated motion of one object improves decisions over using its latest position alone.')
paragraph('The implementation combines a multi-goal variant of A* [1] with short-horizon reservations. It separates the planning algorithm from two adapters. A deterministic headless simulator supplies repeatable measurements. A ROS 2 Humble adapter accepts standard LiDAR and odometry messages for a Gazebo Classic world.')
heading('II. MAP AND SENSOR MODEL')
paragraph('The random-32-32-10 grid comes from the Moving AI benchmark collection [2], distributed here from a public mirror [3]. The 32 by 32 grid has 102 blocked cells. Each cell represents one meter. Coordinates count columns eastward and rows southward from zero. We added exits at (16,31), (16,0), (31,15) and (0,17). These exit locations and the moving obstacle are experimental fixtures.')
paragraph('The robot and obstacle are disks of radius 0.30 m. Each second, 360 equally spaced rays intersect unit wall boxes and the moving disk. Only the nearest return up to 10 m is visible. The sensor model uses exact pose and has no range noise.')
paragraph('The detector rejects endpoints touching a mapped wall within a 12 mm coordinate tolerance. It adds one known radius along the nearest surviving beam to estimate the disk center. This approximation can be biased by occlusion. The controller receives no obstacle ground truth.')
end()
column(1,629)
c.drawImage('results/crossing.png',x,y-142,W,142)
y-=156
paragraph('Fig. 1. At 4 s the robot (white outline) must decide whether to enter the crossing. Orange rings show the predicted obstacle locations. Blue marks the planned detour.',T,8.6)
heading('III. PLANNING METHOD')
sub('A. State and admissible heuristic')
paragraph('A state contains grid cell p and elapsed time t. Each cardinal move or wait costs one second. For the open exit set G, the estimated total arrival cost is')
equation('f(p,t) = g(p,t) + min { |px - ex| + |py - ey| : e in G }.',1)
paragraph('One action reduces Manhattan distance by at most one. The nearest-exit distance is therefore an admissible, consistent lower bound. States sharing a cell after the six-second forecast are merged because their future transition rules are identical. The cheapest arrival dominates later visits.')
sub('B. Prediction and motion checks')
paragraph('The difference of successive visible centers divided by elapsed time estimates velocity. Each component is clipped to plus or minus 1 m/s. A missed detection clears the track. One observation initializes zero velocity. Forecast positions follow a constant-velocity model.')
paragraph('For a candidate robot step and predicted obstacle step, let r be their initial relative position and v their relative displacement over the tick. The minimum separation is')
equation('d = min { || r + u v || : 0 <= u <= 1 }.',2)
paragraph('The minimizing fraction is the projection of -r onto v divided by the squared length of v, clamped to the unit interval. Zero relative motion uses u = 0. Steps closer than 0.75 m are rejected. The simulator scores contact below 0.60 m with a numerical tolerance.')
end()
footer()
column(0,738)
heading('IV. EXPERIMENTAL DESIGN')
paragraph('Starts were (15,16), (16,16) and (17,16). A disk moved back and forth along row 21 between columns 11 and 21 at 0.5 or 1.0 m/s. Twenty integer starting phases sampled a 20 m round trip. Each of the 120 conditions was repeated with three policies, for 360 executions. The simulator stopped on contact, arrival or a 60-step budget.')
paragraph('Static A* ignores dynamic returns. Snapshot A* holds the observed center fixed over the six-step forecast. Predictive A* extrapolates that center. All policies replan every tick, execute only the first action and wait when no path exists. The exit may change after each observation. Optimality applies to the current forecast. Replanning cannot guarantee minimum arrival time against unknown future motion.')
sub('A. Independent validation')
paragraph('A reverse breadth-first search seeded by all exits supplied a reference distance for every open cell. A* matched all 922 distances. From (16,16), closing the current best exit successively changed the minimum from 15 to 16, 17 and 18 steps. Closing all exits returned no path.')
paragraph('The ROS 2 package built with colcon. Eight tests passed, including a wall-only sensor regression, a forced wait, opposite-edge motion, endpoint checks, world structure and callback tests with ROS messages and mocked publishers. The ROS adapter issues planar velocity commands and uses pose feedback. The headless runs execute exact cell steps.')
heading('V. RESULTS')
values=[]
for i,name in enumerate(['Static','Snapshot','Predictive']):
    r = [g[i] for g in groups]
    ok = [int(a['arrival']) for a in r if a['arrival']]
    values.append([name,len(ok),sum(a['status']=='contact' for a in r),
                   f'{mean(ok):.2f}',f'{mean(int(g[i]["arrival"]) for g in common):.2f}'])
table('TABLE I.   OUTCOMES AND MEAN ARRIVAL TIME (s)',
      ['Policy','Reached','Contact','Arrivals','Paired'],values,[59,46,46,49,50])
paragraph('Each row covers 120 trials. The Arrivals column averages that policy’s successful arrivals. Paired uses only the same 110 completed conditions. No run exhausted the budget.',T,8.7)
paragraph('Prediction avoided contact in every tested case. Its minimum measured center separation was 0.8944 m. The extra mean travel time relative to static planning on jointly completed trials was 15.91 - 15.69 = 0.22 s. Comparing successful runs alone would confound travel time with which scenarios survived.')
y -= 9
for name,count in [('Static',10),('Snapshot',8),('Predictive',0)]:
    c.setFont(T,9)
    c.drawString(x,y,name)
    c.setFillColor(HexColor('#24506c'))
    c.rect(x+59,y-1,count*15,9,stroke=0,fill=1)
    c.setFillColorRGB(0,0,0)
    c.drawString(x+64+count*15,y,str(count))
    y-=18
paragraph('Fig. 2. Contacts per 120 trials. Each policy saw the same combinations of start, obstacle phase and speed.',T,8.6)
end()
column(1,738)
heading('VI. INTERPRETATION')
sub('A. Crossing behavior')
paragraph('In the recorded example, the robot starts at (16,16) and a disk moves east from (11,21) at 1 m/s. The direct route would put both centers at (16,21) at 5 s. At 4 s the predictor chooses a westward step. The robot passes behind the disk, returns to column 16 and arrives at the south exit at 17 s. The static lower bound was 15 s.')
table('TABLE II.   CONTACTS BY OBSTACLE SPEED',
      ['Speed','Cases','Static','Snapshot','Predictive'],
      [['0.5 m/s',60,6,4,0],['1.0 m/s',60,4,4,0]],[48,43,44,55,60])
paragraph('The predictive policy changed its selected exit during four runs. It finished 72 times at the south exit, eight at the north and 40 at the west. The east exit was never selected at arrival in the phase sweep. The closure experiment independently exercised that destination.')
sub('B. Failure modes and reproducibility')
paragraph('During development, grazing rays at corners produced false object estimates. Advancing beyond a face could enter a different free cell. The final detector checks all four offsets around each hit. A wall-only test protects this correction. The tolerance may also hide a real object near a wall.')
paragraph('A constant-velocity estimate cannot anticipate reversals. The trial set contains one map, a single known-radius mover, perfect localization and repeatable timing. Counts are descriptive, not estimates of deployment risk. A missed return immediately removes dynamic reservations. An emergency stop alone cannot prevent another object from striking a stationary robot.')
paragraph('Gazebo and its ROS plugins were unavailable on the test host. No Gazebo runtime, DDS transport or hardware result is claimed. A follow-up should measure tracking lag, occlusion recovery and clearance in a running simulator with noisy scans before introducing multiple movers.')
heading('VII. CONCLUSION')
paragraph('On this crossing task, short-term motion estimates reduced contacts while preserving near-shortest travel on shared successful runs. The experiment separates a verified static shortest-path property from observed closed-loop behavior.')
heading('REFERENCES')
for s in ['[1] P. E. Hart, N. J. Nilsson, and B. Raphael, “A formal basis for the heuristic determination of minimum cost paths,” IEEE Trans. Syst. Sci. Cybern., vol. 4, no. 2, pp. 100–107, 1968, doi: 10.1109/TSSC.1968.300136.',
          '[2] Moving AI Lab, “Multi-agent path finding benchmarks,” random-32-32-10.map. https://movingai.com/benchmarks/mapf/',
          '[3] K. Okumura, “pibt2,” map/random-32-32-10.map, GitHub, revision faab5b9. https://github.com/Kei18/pibt2']:
    paragraph(s,T,8.5)
end()
footer()
c.save()
