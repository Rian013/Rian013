"""Level camera, fixed heading. World axes point right, up and vertically out."""
from .vision import TAG, Tracker, detect
import cv2
import numpy as np

DT, F, N = .05, 280., 400
cv2.setNumThreads(1)


def camera(pos, deck, blind=False):
    frame = np.full((N, N, 3), (43, 35, 27), np.uint8)
    if blind:
        return frame
    scale = F / (pos[2] + .85)

    def pixel(xy):
        return tuple(np.rint(N/2 + (xy-pos[:2])*[scale, -scale]).astype(int))

    for k in range(-6, 24):
        x, y = pixel(np.array([k, k]))
        cv2.line(frame, (x, 0), (x, N), (62, 51, 40))
        cv2.line(frame, (0, y), (N, y), (62, 51, 40))
    c = pixel(deck)
    for radius, color in [(.57,(83,80,72)), (.5,(245,217,34)), (.42,(44,37,27))]:
        cv2.circle(frame, c, round(radius*scale), color, -1)
    side = 2*round(.31*scale)
    patch = cv2.resize(TAG, (side,side), interpolation=cv2.INTER_NEAREST)
    patch = np.pad(patch, max(2,round(.15*scale)), constant_values=255)
    y,x = np.array(c[::-1])-len(patch)//2
    x0,y0 = max(x,0), max(y,0)
    x1,y1 = min(x+len(patch),N), min(y+len(patch),N)
    if x1>x0 and y1>y0:
        frame[y0:y1,x0:x1] = patch[y0-y:y1-y,x0-x:x1-x,None]
    return frame


locate = detect


class Pilot:
    def __init__(self, predict=True, gain=2, filtered=True):
        self.filtered = filtered
        self.filter = Tracker()
        self.predict = predict
        self.gain = gain
        self.history = []
        self.mode = 'ACQUIRE'

    def step(self, t, frame, pos):
        target = locate(frame, pos)
        if target is None:
            self.history.clear()
            self.filter = Tracker()
            self.mode = 'HOLD'
            return np.zeros(3)
        self.history.append((t,target))
        self.history = self.history[-9:]
        t0, first = self.history[0]
        velocity = (target-first)/max(DT,t-t0)
        if self.filtered:
            target, velocity = self.filter.update(t, target)
        error = target-pos[:2]
        xy = self.gain*error + (velocity if self.predict else 0)
        xy *= min(1, 1.8/max(1e-6,np.linalg.norm(xy)))
        descend = len(self.history)==9 and np.linalg.norm(error)<.40
        self.mode = 'DESCEND' if descend else 'TRACK'
        return np.r_[xy, -.52 if descend else 0.]


class World:
    def __init__(self, speed=.68, phase=0., outage=4., seed=7):
        self.rng = np.random.default_rng(seed)
        self.wind = np.zeros(2)
        self.speed, self.phase, self.outage = speed, phase, outage
        self.pos = np.array([-1.55,-.95,4.2])
        self.i = 0

    def sense(self):
        t = self.i*DT
        deck = np.array([self.speed*t, .72*np.sin(.83*t+self.phase)])
        frame = camera(self.pos, deck, self.outage<=t<self.outage+.6)
        return t, frame, self.pos.copy(), deck

    def measurement(self, p):
        return p + self.rng.normal(0, [.02,.02,.01])

    def advance(self, cmd):
        self.wind = .91*self.wind + self.rng.normal(0,.035,2)
        self.pos[:2] += DT*self.wind
        self.pos += DT*cmd
        self.pos[2] = max(0., self.pos[2])
        self.i += 1
        t, _, p, d = self.sense() if self.pos[2]==0 or self.i>=320 else (None,)*4
        if t is not None:
            miss = np.linalg.norm(p[:2]-d)
            return ('timeout' if p[2]>0 else 'landed' if miss<=.15 else 'miss'), t, miss
