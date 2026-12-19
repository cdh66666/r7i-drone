from fusion_run import *
import math,random
rng=random.Random(461)
start=json.loads(Path('logs/first4.json').read_text())
def score(a):
    bits=[]
    for rows in (a, [r for j,r in enumerate(a) if j%18==6]):
        bits.append(st.mean(r[0]+.26*r[1]+1.35*r[3]+95*r[8]+5*r[9]+100*r[10] for r in rows)+.32*max(r[0]+r[1]*.5+1.1*r[3]+10*r[9] for r in rows))
    return bits[0]+bits[1]*.55+st.mean(r[3]*3+180*r[8]+5*r[9] for r in a)
def mutate(v,s):
    return [min(hi,max(lo,x*math.exp(rng.gauss(0,s)))) for x,(lo,hi) in zip(v,[(3,90),(1.5,22),(1.3,15),(.06,.85),(.3,1.4),(.005,.24),(.01,.11),(.04,.32),(.11,1.2),(.01,.9),(90,1400)])]
elite=[start]
for j in range(10):
    rows=elite+[mutate(rng.choice(elite),.32*.88**j) for _ in range(40)]
    a=batch([cfg(r) for r in rows],[230+j,290+j])
    elite=[rows[i] for i in sorted(range(len(rows)),key=lambda i:score(a[i]))[:6]]
    show(a[rows.index(elite[0])])
a=batch([cfg(r) for r in elite],range(303,317))
i=min(range(len(a)),key=lambda i:score(a[i]))
show(a[i]);print(elite[i])
Path('logs/params4.json').write_text(json.dumps(elite[i])+'\n')
