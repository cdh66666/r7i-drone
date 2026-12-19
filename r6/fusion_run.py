import os
os.environ['R6_FUSION4']='1'
from experiment import *
ref=[10,5,4,.22,1,.1,.025,.04,.035,0,500]
def cfg(p,flag=281,noise=1):
    return (flag,.05,.45,noise,*p)
def batch(rows,ids):
    tasks=[(k,m,v,nom,None) for v in rows for k in ids for m in (0,1)]
    out=list(pool.map(run,tasks))
    n=len(ids)*2
    return [[r for a in out[i:i+n] for r in a] for i in range(0,len(out),n)]
def show(a):
    print([(round(st.median(z),4),round(max(z),4)) for i,z in enumerate(zip(*a)) if i in [0,1,2,3,8,9,10]],flush=True)
if __name__=='__main__':
    for a in batch([cfg(ref,25)]+[cfg([kp,kv,inner,damp,ff,.095,.025,.04,.035,0,500]) for kp,kv,inner,damp,ff in [(10,5,4,.22,1),(24,8,6,.32,1),(8,4,6,.35,.7),(10,5,3,.12,.8)]],[80,81,82]):show(a)
