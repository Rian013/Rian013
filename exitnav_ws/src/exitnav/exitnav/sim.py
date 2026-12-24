"""Ideal 360-beam lidar and synchronous motion. No simulator truth enters A*."""
from functools import lru_cache
import csv
import json
from math import pi, dist
from pathlib import Path
import numpy as np
from .core import EXITS, START, RADIUS, astar, clearance, detect, load, Track

MAP = 'maps/random-32-32-10.map'
STEP = pi/180
ANGLES = np.arange(360)*STEP
D = np.array([np.cos(ANGLES), -np.sin(ANGLES)])
POLICIES = ('static', 'snapshot', 'predictive')


class Sensor:
    def __init__(self, floor):
        self.walls = np.array([(x,y) for x in range(32) for y in range(32)
                               if (x,y) not in floor])

    @lru_cache(maxsize=256)
    def walls_at(self, pos):
        # Slab ray intersection with all occupied unit squares.
        delta = self.walls - pos
        direction = np.where(abs(D)<1e-12, 1e-12, D)
        near = (delta[:,:,None]-.5)/direction
        far = (delta[:,:,None]+.5)/direction
        enter = np.minimum(near,far).max(axis=1)
        leave = np.maximum(near,far).min(axis=1)
        return np.where((enter > 0) & (enter <= leave),enter,np.inf).min(axis=0)

    def scan(self, pos, obstacle):
        delta = np.array(obstacle)-pos
        along = delta @ D
        h2 = RADIUS**2 - delta@delta + along**2
        disk = np.where((along>0) & (h2>=0), along-np.sqrt(h2.clip(min=0)), np.inf)
        return np.minimum(10., np.minimum(self.walls_at(pos), disk))


def actor(t, phase, speed):
    return 21-abs((phase+speed*t)%20-10), 21


def run(floor, sensor, policy, phase, speed, start=START, goals=EXITS):
    track = Track()
    pos = start
    log = []
    minimum = 100.
    changes = waits = hits = 0
    previous = None
    status = 'timeout'
    for t in range(60):
        c = actor(t,phase,speed)
        z = detect(floor, (*pos,0), sensor.scan(pos,c), 0, STEP)
        hits += int(z is not None)
        pred = track.update(z,t)
        if policy == 'static':
            pred = []
        elif policy == 'snapshot' and pred:
            pred = [z]*len(pred)
        plan = astar(floor,pos,goals,pred)
        log.append(dict(t=t, robot=pos, obstacle=c, detection=z, plan=plan, prediction=pred))
        if pos in goals:
            status = 'arrived'
            break
        if plan:
            changes += int(previous is not None and plan[-1]!=previous)
            previous = plan[-1]
        nxt = plan[1] if len(plan)>1 else pos
        waits += int(nxt == pos)
        d = clearance(pos,nxt,c,actor(t+1,phase,speed))
        minimum = min(minimum,d)
        if d < 2*RADIUS-1e-9:
            status = 'contact'
            break
        pos = nxt
    return dict(policy=policy, phase=phase, speed=speed, start_x=start[0],
                status=status, arrival=t if status=='arrived' else '',
                exit=EXITS.index(pos) if status=='arrived' else '',
                min_distance=round(minimum,4), waits=waits, changes=changes,
                detections=hits), log


def main():
    f = load(MAP)
    sensor = Sensor(f)
    results = []
    for x in (15,16,17):
        for speed in (0.5,1.0):
            for phase in range(20):
                for policy in POLICIES:
                    row,log = run(f,sensor,policy,phase,speed,(x,16))
                    results.append(row)
                    if (x,speed,phase)==(16,1.,0):
                        Path('results/'+policy+'.json').write_text(json.dumps(log,indent=1))
    with open('results/trials.csv','w',newline='') as out:
        writer = csv.DictWriter(out,fieldnames=results[0])
        writer.writeheader()
        writer.writerows(results)
    for p in POLICIES:
        rows = [r for r in results if r['policy']==p]
        good = [r for r in rows if r['status']=='arrived']
        print(p, len(good), 'arrivals', sum(r['status']=='contact' for r in rows),
              'contacts',round(sum(r['arrival'] for r in good)/len(good),3),
              'mean arrival',sum(r['changes']>0 for r in rows),'exit switches')

if __name__ == '__main__':
    main()
