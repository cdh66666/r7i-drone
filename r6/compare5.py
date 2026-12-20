import os
os.environ['R6_SENSOR11']=os.environ['R6_ORIGIN5']='1'
from fusion_run import *
p=json.loads(Path('logs/params4.json').read_text())
def variant(mode,v=p,g=.55,a=.04,w=.25):return (*cfg(v,1817),mode,g,a,w)
def summary(rows):
    for m in (0,1):
        part=[r for i,r in enumerate(rows) if i//18%2==m]
        print(m,[round(st.median(r[j] for r in part),2) for j in (0,1,2,3,8,9,11,13)],flush=True)
if __name__=='__main__':
    vs=[variant(j) for j in range(4)]
    for v,rows in zip(vs,batch(vs,range(295,303))):
        summary(rows)
        print([round(x,3) for x in run((1115,1,v,nom,None))[6]])
