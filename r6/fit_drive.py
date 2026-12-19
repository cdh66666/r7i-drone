"""Estimate effective command-to-telemetry lag from the public flight, SI time."""
import numpy as np,json
from scipy.signal import lfilter
from pathlib import Path
d=np.genfromtxt('../docs/validation/v12.39-r-blackbox-verified.csv',delimiter=',',skip_header=2)
mask=(d[:,45]>350)&(d[:,45]<650)&(d[:,1]>350)
pieces=np.split(d[mask],np.where(np.diff(d[mask,0])>6)[0]+1)
a=max(pieces,key=len)
t=np.arange(a[0,0],a[-1,0],2)
print(len(t),t[0],t[-1])
u=a[np.searchsorted(a[:,0],t,'right')-1]
x=u[:,11:15]*u[:,25,None]/3600
y=u[:,29:33]
k=int(.65*len(t))
def fit(p):
    A=p[200:k];B=y[200:k]
    slope=((A-A.mean(0))*(B-B.mean(0))).sum(0)/((A-A.mean(0))**2).sum(0)
    intercept=B.mean(0)-A.mean(0)*slope
    error=(p*slope+intercept-y)**2
    return error[200:k].mean()**.5,error[k:].mean()**.5,slope,intercept
best=(float('inf'),)
for tau in range(2,101,2):
    r=np.exp(-2/tau)
    z=lfilter([1-r],[1,-r],x,axis=0)
    for delay in range(0,17,2):
        f=fit(np.roll(z,delay//2,axis=0))
        if f[0]<best[0]:best=(*f,tau,delay)
train,test,slope,offset,tau,delay=best
rpm=np.sqrt((y[200:k]**2).mean())
p=dict(start_ms=int(t[0]),split_ms=int(t[k]),end_ms=int(t[-1]),tau_ms=tau,delay_ms=delay,rpm_per_unit=slope.tolist(),offset_rpm=offset.tolist(),train_rmse=train,test_rmse=test,static_test_rmse=fit(x)[1],hover_rpm=rpm)
print(p)
Path('logs/drive.json').write_text(json.dumps(p,indent=2)+'\n')
