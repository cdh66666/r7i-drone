from level_a import *
import random
r=random.Random(58)
train=[(616,1),(720,0),(815,1)]
def calc(v):
    data=[run((s,m,v,nom,None)) for s,m in train]
    rows=[a for group in data for a in group]
    return [st.mean(a[k] for a in rows) for k in (0,3,9,13,12,5)]+[st.mean(a[6][k] for a in data) for k in (0,3,9,13)]
ref=calc(old)
def rank(v):
    a=calc(v)
    ratio=[x/max(.01,y) for x,y in zip(a,ref)]
    return sum(w*x+max(0,x-1)*4 for x,w in zip(ratio,[1,.4,.5,3,.1,1,1,.2,.5,3])),v
best=[]
for gen in range(12):
    vs=[]
    for i in range(50):
        v=list(r.choice(best)[1] if best and i<46 else level(trim=.32,fast=.58,lead=.08))
        for k,lo,hi in [(1,.026,.08),(4,3,16),(5,1.2,6),(6,5,13),(7,.03,.35),(8,.82,1.12),(9,.01,.2),(10,.009,.05),(13,.28,1),(15,.11,.8),(16,.15,.9)]:
            if r.random()<.5:v[k]=max(lo,min(hi,v[k]*r.uniform(.65,1.45)))
        vs.append(tuple(v))
    best=sorted(best+list(pool.map(rank,vs)))[:10]
    print(gen,best[0][0],flush=True)
    Path('logs/level_fit.json').write_text(json.dumps(best))
