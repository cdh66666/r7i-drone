from sensor_run import extend11
import os
os.environ['R6_SENSOR11']='1'
from fusion_run import *
import random,math
rng=random.Random(625)
p=json.loads(Path('logs/params4.json').read_text())
def score(a):
    def axis(r):return r[0]+.16*r[1]+3*r[3]+2*r[2]+180*r[8]+10*r[9]+95*r[10]
    loss=[axis(r) for r in a]
    return st.mean(loss)+.35*max(loss)+.4*st.mean(loss[6::18])
best=[p]
for j in range(7):
    rows=best[:]
    for i in range(36):
        v=rng.choice(best)
        rows.append([min(b,max(a,x*math.exp(rng.gauss(0,.23*.86**j)))) for x,(a,b) in zip(v,[(2,30),(1,15),(3,12),(.06,.6),(.5,1.1),(.002,.15),(.004,.05),(.035,.24),(.1,1.5),(.04,.75),(90,1600)])])
    data=batch([cfg(r,1817) for r in rows],[335+j,445+j])
    best=[rows[i] for i in sorted(range(len(data)),key=lambda i:score(data[i]))[:6]]
data=batch([cfg(r,1817) for r in best],range(495,508))
i=min(range(len(data)),key=lambda i:score(data[i]))
show(data[i])
Path('logs/filter_gains.json').write_text(json.dumps(best[i])+'\n')
print(best[i])
