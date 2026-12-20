"""Run inside r6/ using WSL. No camera, telemetry input or hardware access."""
from level_a import *
new=level(inner=7.4,damp=.16,rate=.55,kp=4,kv=3.1,ff=.88,lead=.095,
          filt=.023,trim=.27,fast=.44,brake=.58,follow=.92)
def paired(route,variants=(old,new),prefix='logs/level_',first=13100):
    if route:os.environ['A_ROUTE']='1'
    else:os.environ.pop('A_ROUTE',None)
    if route==2:os.environ['A_SNAP']='1'
    else:os.environ.pop('A_SNAP',None)
    stem=prefix+('hold','stop','snap')[int(route)]
    with open(stem+'.csv','w',newline='') as f:
        w=csv.writer(f)
        w.writerow('version,seed,model,case,path,odom,error,peak,tilt,clips,roll,pitch,hp_angle,hp_rate,hp_pos,peakZ,tiltRms,rollAC,stopPath,stopMAE,stopSpeed'.split(','))
        for i,v in enumerate(variants):
            sample=run((1115,1,v,nom,stem+str(i)+'.csv'))[6]
            rows=batch([v],range(first,first+16))[0]
            for k,row in enumerate(rows):w.writerow([i,first+k//36,k//18%2,k%18+1,*row])
            fields=(14,15,16,11) if route else (0,3,9,12,13,11)
            print(stem,i,'example',[round(sample[k],3) for k in fields],
                  'median',[round(st.median(a[k] for a in rows),3) for k in fields],
                  'clips',sum(a[5] for a in rows),flush=True)
if __name__=='__main__':
    paired(False)
    paired(True)
    paired(2)
