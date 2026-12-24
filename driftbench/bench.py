import math as m
import cmath
import random
import statistics
import csv
import json
from pathlib import Path

DT = 0.02
LINK = 180
CASES = {
    "Clean": (0, False, 0),
    "Lag": (8, False, 0),
    "Clutter": (0, False, 0.08),
    "Blackout": (0, True, 0),
    "Combined": (8, True, 0.08),
}
POLICIES = ("Raw", "Filtered", "Predictive")

def tip(q):
    a, b = q
    return LINK * (cmath.rect(1, a) + cmath.rect(1, a + b))

def move(q, goal):
    c = min(1, abs(goal) / (2 * LINK))
    half = m.acos(c)
    desired = (m.atan2(goal.imag, goal.real) - half, 2 * half)
    def step(angle, target):
        delta = m.remainder(target - angle, 2 * m.pi)
        return angle + max(-2 * DT, min(2 * DT, delta))
    return tuple(map(step, q, desired))

class Tracker:
    def __init__(self, mode):
        self.mode = mode
        self.q = (0., 1.4)
        self.p = self.v = 0j
        self.last = None
        self.candidate = None

    def tick(self, t, frame):
        state = "coast"
        if frame is not None:
            stamp, z = frame
            if self.last is None or self.mode == "Raw":
                self.p, self.last = z, stamp
                state = "update"
            elif stamp > self.last:
                h = (stamp - self.last) * DT
                prior = self.p + h * self.v
                error = z - prior
                if h > 0.4:
                    previous = self.candidate
                    self.candidate = frame
                    if not previous or not 0 < stamp - previous[0] <= 4 or abs(z - previous[1]) > 30:
                        return "hold"
                    self.candidate = None
                if h > 0.4 or abs(error) <= 35 + 100 * h:
                    self.p = z if h > 0.4 else prior + 0.65 * error
                    self.v = 0j if h > 0.4 else self.v + 0.14 * error / h
                    self.last = stamp
                    state = "update"
                else:
                    state = "reject"
        age = (t - self.last) * DT if self.last is not None else m.inf
        if age > 0.30:
            return "hold"
        lead = age if self.mode == "Predictive" else 0
        self.q = move(self.q, self.p + lead * self.v)
        return state

def trial(case, seed):
    lag, missing, noise = CASES[case]
    rng = random.Random(seed)
    arms = [Tracker(name) for name in POLICIES]
    frames = []
    errors = [[] for arm in arms]
    queue = {}
    for t in range(600):
        s = t * DT
        truth = complex(175 + 90*m.sin(1.6*s), 155 + 70*m.sin(2.4*s))
        if t % 2 == 0:
            z = truth + complex(rng.gauss(0, 3), rng.gauss(0, 3))
            if rng.random() < noise and t > 0:
                z += complex(-110, 95)
            if not (missing and 250 <= t < 295):
                queue[t + lag] = (t, z)
        packet = queue.pop(t, None)
        row = [truth, packet[1] if packet else None]
        for i, arm in enumerate(arms):
            event = arm.tick(t, packet)
            point = tip(arm.q)
            row.extend([cmath.rect(LINK, arm.q[0]), point, event])
            if t >= 50:
                errors[i].append(abs(point - truth))
        frames.append(row)
    return frames, [m.sqrt(statistics.mean(x*x for x in e)) for e in errors]

def build():
    replay = {}
    with open("scores.csv", "w", newline="") as file:
        writer = csv.writer(file)
        writer.writerow(["case", "seed", *POLICIES])
        for case in CASES:
            scores = []
            for seed in range(30):
                frames, values = trial(case, seed)
                scores.append(values)
                writer.writerow([case, seed, *values])
                if seed == 0:
                    replay[case] = [frames]
            means = [round(statistics.mean(v), 2) for v in zip(*scores)]
            replay[case].append(means)
            print(case, means)
    def xy(z):
        return [round(z.real, 2), round(z.imag, 2)]
    data = json.dumps(replay, default=xy, separators=(",", ":"))
    html = Path("viewer.html").read_text().replace("REPLAY_DATA", data)
    Path("index.html").write_text(html)

if __name__ == "__main__":
    build()
