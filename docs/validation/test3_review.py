"""Review retained test3 flights without equating onboard odometry to ground truth."""
from pathlib import Path
import json
import numpy as np
from scipy.signal import periodogram, butter, sosfiltfilt

folder=Path(__file__).resolve().parent
log=folder/'rc10-test3-20261220.csv'
data=np.genfromtxt(log,names=True,skip_header=1,delimiter=',')
assert len(data)==17456 and np.all(np.diff(data['logTick'])==1)
def review(rows):
    t=rows['ms']
    ok=(rows['cmd']==533)&(rows['rangeMm']>400)&(rows['rangeMm']<600)
    for k in ['stR','stP','stY','chirpR','chirpP']:
        ok &= rows[k]==0
    ok &= (rows['age']<250)&(rows['fq']>=25)
    pieces=[]
    for a,b in np.flatnonzero(np.diff(np.r_[0,ok,0])).reshape(-1,2):
        breaks=np.flatnonzero((np.diff(t[a:b])>20)|(np.diff(t[a:b])<=0))+a+1
        for u,v in zip([a,*breaks],[*breaks,b]):
            if u<v:pieces.append((u,v))
    report=dict(flight=int(rows['flight'][0]),durationMs=int(t[-1]-t[0]),
                rows=len(rows),lastRangeMm=int(rows['rangeMm'][-1]),
                lastThrottle=int(rows['thr'][-1]),maxAgeMs=int(rows['age'].max()))
    if not pieces:return report
    left,right=max(pieces,key=lambda uv:t[uv[1]-1]-t[uv[0]])
    r=rows[left:right]
    ms=r['ms']
    report.update(startMs=int(ms[0]),endMs=int(ms[-1]),longestMs=int(ms[-1]-ms[0]),
                  flowMin=int(r['fq'].min()),maxGapMs=int(np.diff(ms).max()) if len(ms)>1 else 0)
    if ms[-1]-ms[0]<10000:return report
    tick=np.arange(ms[0],ms[-1],2)
    def channel(key):return np.interp(tick,ms,r[key])
    for name,values in [('roll',channel('roll')),('gr',channel('gr')),
                        ('request',channel('roll')+channel('spR')/5.5),
                        ('motorDiff',(channel('o1')-channel('o2')+channel('o3')-channel('o4'))/4),
                        ('rpmDiff',(channel('rpm1')-channel('rpm2')+channel('rpm3')-channel('rpm4'))/4)]:
        f,p=periodogram(values,fs=500,window='hann')
        band=(f>=3)&(f<=10)
        filtered=sosfiltfilt(butter(2,[3,10],btype='bandpass',fs=500,output='sos'),values)
        report[name]=dict(mean=float(values.mean()),sd=float(values.std()),
                          peak3to10Hz=float(f[band][p[band].argmax()]),sd3to10=float(filtered.std()))
    arc=np.r_[0,np.cumsum(np.hypot(np.diff(r['px']),np.diff(r['py'])))]
    metrics=[]
    for a in np.flatnonzero(ms+10000<=ms[-1]):
        end=ms[a]+10000
        b=ms.searchsorted(end)
        x,y=r['px'][a:b+1].copy(),r['py'][a:b+1].copy()
        for z in (x,y):
            z[-1]=np.interp(end,ms[b-1:b+1],z[-2:])
        metrics.append([np.interp(end,ms,arc)-arc[a],np.hypot(x-x[0],y-y[0]).max()])
    report.update(windows=len(metrics),onboardPathRangeMm=np.percentile(metrics,[0,100],axis=0)[:,0].tolist(),
                  onboardMaxExcursionMm=float(np.max(metrics,axis=0)[1]))
    return report
result=[review(data[data['flight']==k]) for k in (1,2)]
print(result)
(folder/'test3_review.json').write_text(json.dumps(result,indent=2)+'\n')
