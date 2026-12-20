"""Diagnostic only. Frame times inferred from the first blackbox row per sequence."""
import numpy as np
a=np.genfromtxt('../docs/validation/v12.39-r-blackbox-verified.csv',delimiter=',',skip_header=1,names=True)
t=a['ms']
i=np.flatnonzero(np.diff(a['flowSeq'])==1)+1
i=i[(t[i]>=241422)&(t[i]<275074)]
dt=np.diff(t[i])
assert np.all(np.diff(a['flowSeq'][i])==1)
print('frames, dt percentiles',len(i),np.percentile(dt,[0,5,50,95,100]))
k=.15+.046/((a['altEst']-a['terrOff'])[i[1:]]*.001)
train=t[i[2:]]<263296
val=t[i[1:-1]]>=263296
for axis,rate in [('dx','gr'),('dy','gp')]:
    counts=a[axis][i[1:]]
    y=np.diff(counts/dt*20)
    def residual(x,mask):
        return np.sqrt(np.mean((y[mask]+np.diff(x/dt*20)[mask])**2))
    candidates=[]
    for delay in range(0,33,2):
        end=t[i[1:]]-delay
        gyro=np.mean([np.interp(end-dt*f,t,a[rate]) for f in (np.arange(20)+.5)/20],axis=0)
        for scaled in (False,True):
            x=k*gyro*(dt/20 if scaled else 1)
            if not delay:print(axis,'dtScaled',scaled,'val',residual(x,val))
            z=np.diff(x/dt*20)
            gain=-np.dot(z[train],y[train])/np.dot(z[train],z[train])
            candidates.append((residual(x*gain,train),delay,scaled,gain,residual(x*gain,val)))
    print(axis,'train rms, delay, dtScaled, gain, held rms',min(candidates))
