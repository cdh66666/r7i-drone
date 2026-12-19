"""Linux/WSL. Reproduce the host-only joint gain search without touching baseline outputs."""
from pathlib import Path
from concurrent.futures import ThreadPoolExecutor
from statistics import median,mean
import random,math,subprocess,tempfile,csv
rng=random.Random(651)
base=list(map(float,Path('logs/cal-jobs.txt').read_text().split()))
base[4]=int(base[4])
src=Path('hover.cpp').read_text().replace('double worst=0','double err=0,peak=0,worst=0').replace('   ox=posEstX;', '''   err+=pow(X.x-posEstX,2)+pow(Y.x-posEstY,2);
   peak=max(peak,hypot(X.x,Y.x));
   ox=posEstX;''').replace(' metrics.report(', ' metrics.qpath=1000*sqrt(err/7501); metrics.x2=peak*peak*1e6*metrics.n; metrics.sx=0; metrics.report(')
src=src.replace('if(tau==.20f && bias==0 && noisy)','if(getenv("R6_TRACE") && tau==.20f && bias==0 && noisy)').replace('logs/r6_trace.csv','logs/v2_trace.csv')
tmp=tempfile.TemporaryDirectory()
exe=tmp.name+'/test'
subprocess.run(['g++','-O3','-std=c++17','-DCALIBRATE','-I.','-x','c++','-','-o',exe],input=src,text=True,check=True)
pool=ThreadPoolExecutor(6)
def job(row,seed,m):
    return ' '.join(map(str,[seed,*row[1:-1],m]))+'\n'
def chunk(s):
    out=subprocess.check_output([exe],input=s,text=True)
    a=[list(map(float,l.split())) for l in out.splitlines()]
    assert len(a)==18*s.count('\n') and all(math.isfinite(x) for r in a for x in r)
    return a
def evaluate(row,seeds):
    return chunk(''.join(job(row,k,m) for k in seeds for m in (0,1)))
def score(a,ref):
    loss=[]
    for m in (0,1):
        part=[(r,b) for j,(r,b) in enumerate(zip(a,ref)) if j//18%2==m]
        delta=[r[10]-b[10] for r,b in part]
        d=mean(delta)+.14*max(delta)+.14*(max(r[10] for r,b in part)-max(b[10] for r,b in part))
        for col,weight in [(12,.57),(15,.25)]:
            d+=weight*(mean(r[col]-b[col] for r,b in part)+.5*max(0,max(r[col] for r,b in part)-max(b[col] for r,b in part)))
        d+=.3*max(0,max(r[11] for r,b in part)-max(b[11] for r,b in part))
        d+=10*max(0,max(max(r[13:15]) for r,b in part)-max(max(b[13:15]) for r,b in part))
        loss.append(d)
    return max(loss)+.2*sum(loss)+.3*loss[1]
def rank(rows,seeds):
    results=list(pool.map(lambda r:evaluate(r,seeds),rows))
    ref=evaluate(base,seeds)
    order=sorted(range(len(rows)),key=lambda i:score(results[i],ref))
    a=results[order[0]]
    print(len(rows),seeds[0],round(score(a,ref),2),[round(mean(r[i] for r in a),2) for i in (10,11,12,15)],flush=True)
    return [rows[i] for i in order]
def mutate(row,step):
    v=row.copy()
    for i,scale in [(8,.12),(9,.23),(10,.9),(11,.58),(12,.36),(13,.28),(14,.37),(16,.8),(17,.85),(18,.45),(19,.65),(20,.65),(21,.7),(22,.7),(23,.6),(24,.38),(25,.36),(33,.6)]:
        v[i]*=math.exp(rng.gauss(0,scale*step))
    for i,lo,hi in [(8,.14,.26),(9,.4,1.7),(10,.002,.20),(16,.001,.04),(17,.0,.025),(18,.025,.6),(33,.035,.5)]:
        v[i]=min(hi,max(lo,v[i]))
    v[32]=max(0,min(.4,v[32]+rng.gauss(0,.08*step)))
    return v
import sys
if '--holdout' in sys.argv:
    v=list(map(float,Path('logs/v2-jobs.txt').read_text().split()))
    v[4]=6
    with open('logs/holdout.csv','w',newline='') as f:
        w=csv.writer(f)
        w.writerow(['version','seed','model','case','body_mm','observer_mm','error_rms_mm','roll_rms_dps','pitch_rms_dps','peak_mm'])
        for name,row in [('robust',base),('v2',v)]:
            for k,a in enumerate(pool.map(lambda k:evaluate(row,[k]),range(4000,4096)),4000):
                for j,r in enumerate(a):w.writerow([name,k,j//18,j%18+1,*r[10:16]])
    sys.exit()
prior=list(map(float,Path('logs/round2.txt').read_text().split()))
prior[4]=6
other=list(map(float,Path('logs/round3.txt').read_text().split()))
other[4]=6
elite=[base,prior,other]
for g in range(7):
    candidates=[base,prior,other]+elite
    for _ in range(72):
        v=rng.choice(elite).copy()
        for start,end in [(8,11),(11,15),(16,18),(18,20),(20,24),(24,26),(32,34)]:
            w=rng.choice(elite+[prior,other])
            frac=rng.random()
            for i in range(start,end):v[i]+=frac*(w[i]-v[i])
        candidates.append(mutate(v,.08*.85**g))
    elite=rank(candidates,[201+g,211+g,221+g])[:10]
best=rank([base]+elite,list(range(341,361)))[0]
Path('logs/v2-jobs.txt').write_text(job(best,1115,1))
seeds=[i+j for i in [500,800,1100] for j in range(32)]
with open('logs/paired.csv','w',newline='') as f:
    w=csv.writer(f)
    w.writerow(['version','seed','model','case','body_mm','observer_mm','error_rms_mm','roll_rms_dps','pitch_rms_dps','peak_mm'])
    for name,row in [('robust',base),('v2',best)]:
        data=list(pool.map(lambda k:evaluate(row,[k]),seeds))
        for k,a in zip(seeds,data):
            for j,r in enumerate(a):w.writerow([name,k,j//18,j%18+1,*r[10:16]])
        for m in (0,1):
            a=[r for b in data for r in b[18*m:18*(m+1)]]
            print(name,m,[(round(median(r[i] for r in a),2),round(max(r[i] for r in a),2)) for i in range(10,16)],flush=True)
import os
subprocess.run([exe],input=job(best,1115,1),env=dict(os.environ,R6_TRACE='1'),text=True,stdout=subprocess.DEVNULL,check=True)
