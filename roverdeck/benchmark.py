import os
os.environ["OPENBLAS_NUM_THREADS"]="1"
import csv
from itertools import product
from collections import Counter
from roverdeck.core import World, Pilot

with open('results/trials.csv','w') as f:
    out = csv.writer(f)
    out.writerow('filter feedforward gain speed phase blackout_s outcome time_s error_m'.split())
    for filt,flag,gain in [(True,False,2),(True,False,5),(False,True,2),(True,True,2)]:
        counts = Counter()
        for case in product([.32,.52,.68,.86],[-1,0,1],[3.,4.,6.]):
            world, pilot = World(*case, seed=sum(counts.values())+11), Pilot(flag,gain,filt)
            while True:
                t,frame,pos,_ = world.sense()
                result = world.advance(pilot.step(t,frame,world.measurement(pos)))
                if result:
                    counts[result[0]] += 1
                    out.writerow([filt,flag,gain,*case,*result])
                    break
        print("filter", filt, "feedforward", flag, "gain", gain, counts)
