import os
os.environ['R6_SENSOR11']='1'
os.environ.pop('R6_ORIGIN5',None)
from fusion_run import *
p=json.loads(Path('logs/params4.json').read_text())
def score(v):
    rows=[a for s,m in [(212,1),(303,0),(515,1)] for a in run((s,m,v,nom,None))]
    return sum(a[0]+3*a[3]+3*a[2]+18*a[9]+100*max(0,a[9]-4)+a[5] for a in rows),v
if __name__=='__main__':
    import random
    r=random.Random(90)
    best=[]
    for gen in range(9):
        vs=[]
        for i in range(48):
            a=r.choice(best)[1] if best and i<43 else cfg(p,14105)
            b=list(a)
            for j in [1,*range(4,15)]:
                if r.random()<.65:b[j]*=r.uniform(.65,1.35)
            vs.append(tuple(b))
        best=sorted(best+list(pool.map(score,vs)))[:8]
        Path('logs/fit6.json').write_text(json.dumps(best))
        print(gen,best[0][0],flush=True)
