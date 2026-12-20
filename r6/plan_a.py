import os
os.environ['R6_A']='1'
from run6 import *
def candidate(ff=.78,lead=.032,inner=6,damp=.06,rate=.54):
    return (14105,.053,.45,1,3.5,2.3,inner,damp,ff,lead,.024,.09,.35,rate,1200)
if __name__=='__main__':
    vs=[cfg(p,1817),candidate(.82,.03,8,.12,.65)]
    for i,v in enumerate(vs):
        a=run((1115,1,v,nom,'logs/planA%d.csv'%i))[6]
        print(i,a)
    with open('logs/planA.csv','w',newline='') as f:
        w=csv.writer(f)
        w.writerow('variant,seed,model,case,path,odom,error,peak,tilt,clips,roll,pitch,hp_angle,hp_rate,hp_pos,peakZ,tiltRms'.split(','))
        for i,rows in enumerate(batch(vs,range(11200,11216))):
            for k,row in enumerate(rows):w.writerow([i,11200+k//36,k//18%2,k%18+1,*row])
            print(i,[round(st.median(r[k] for r in rows),3) for k in [0,2,3,9,11,12]],sum(r[0]<=50 and r[3]<5 for r in rows))
