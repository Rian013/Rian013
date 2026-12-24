"""Group replay and continuous swept-disk checks for a single-file evacuation."""
from itertools import combinations
from pathlib import Path
import json
from .core import EXITS, clearance, load
from .sim import actor, MAP

PEOPLE = 4
OUT = ((0,1),(0,-1),(1,0),(-1,0))


def extend(goal, n):
    dx,dy=OUT[EXITS.index(tuple(goal))]
    return goal[0]+n*dx,goal[1]+n*dy


def replay(trace, phase=0, speed=1):
    leader=[tuple(r['robot']) for r in trace]
    if leader[-1] not in EXITS:
        raise ValueError('Unfinished guide route')
    exit_cell=leader[-1]
    trail=[(16,16-i) for i in range(PEOPLE,0,-1)]+[leader[0]]
    frames=[]
    for t,pos in enumerate(leader+[extend(exit_cell,i) for i in range(1,PEOPLE+2)]):
        if pos!=trail[-1]:
            trail.append(pos)
        group=trail[-PEOPLE-1:][::-1]
        departed=sum(p not in EXITS and (min(p)<0 or max(p)>31) for p in group[1:])
        frames.append(dict(t=t,group=group,cart=actor(t,phase,speed),departed=departed,
                           route=trace[t]['plan'] if t<len(trace) else []))
    return frames


def verify(frames,floor):
    smallest=100.
    for a,b in zip(frames,frames[1:]):
        old=a['group']+[a['cart']]
        new=b['group']+[b['cart']]
        for p,q in zip(old,new):
            if abs(p[0]-q[0])+abs(p[1]-q[1])>1.0001:
                raise ValueError('Discontinuous step')
            if min(q)>=0 and max(q)<=31 and tuple(q) not in floor:
                raise ValueError('Entered shelving')
        for i,j in combinations(range(len(old)),2):
            sep=clearance(old[i],new[i],old[j],new[j])
            smallest=min(sep,smallest)
            if sep<.60:
                raise ValueError(f'Conflict at tick {a["t"]} between {i} and {j}')
    if frames[-1]['departed']!=PEOPLE:
        raise ValueError('Guide arrived without the full group')
    return smallest


if __name__=='__main__':
    frames=replay(json.loads(Path('results/predictive.json').read_text()))
    print('minimum separation',verify(frames,load(MAP)), 'completion',frames[-1]['t'])
    Path('results/escort.json').write_text(json.dumps(frames))
