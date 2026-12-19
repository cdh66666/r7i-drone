import os
os.environ['R6_SENSOR11']='1'
from fusion_run import *
p=json.loads(Path('logs/params4.json').read_text())
new=json.loads(Path('logs/filter_gains.json').read_text())
versions=[cfg(p,281),cfg(p,1817),cfg(new,1817),cfg(p,3865)]
with open('logs/filter_pairs.csv','w',newline='') as f:
    w=csv.writer(f);w.writerow('version,seed,model,case,path,observer,error,peak,tilt,clips,roll,pitch,hp5_deg,hp10_dps,hp5_mm'.split(','))
    for j,v in enumerate(versions):
        print(j,run((1115,1,v,nom,'logs/review%d.csv'%j))[6],flush=True)
        rows=batch([v],range(8800,8896))[0]
        for i,r in enumerate(rows):w.writerow([j,8800+i//36,i//18%2,i%18+1,*r])
        for m in (0,1):show([r for i,r in enumerate(rows) if i//18%2==m])
