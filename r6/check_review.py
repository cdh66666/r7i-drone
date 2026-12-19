"""Validate actual signal traces, not interpolated video pixels."""
import numpy as np, imageio_ffmpeg as ff
from scipy.signal import butter,sosfilt
a=np.loadtxt('logs/review1.csv',delimiter=',')
assert a.shape==(7501,30) and np.isfinite(a).all()
assert np.array_equal(a[:,0],np.arange(7501)*2)
for axis in range(2):
    dt=.002
    accel=a[:,13+axis]
    filt=np.empty_like(accel)
    filt[0]=accel[0]
    for j in range(1,len(a)):
        filt[j]=filt[j-1]+(1-np.exp(-219.91149*dt))*(accel[j]-filt[j-1])
    assert np.allclose(a[:,23+axis],filt,atol=2e-6)
    raw=a[:,19+axis]
    low=raw[0];dg=0
    alpha=1-np.exp(-376.99112*dt)
    for j in range(1,len(a)):
        change=alpha*(raw[j]-low)
        low+=change
        dg+=(change/dt-dg)/3
        assert abs(low+dt*(1-alpha)/alpha*dg-a[j,21+axis])<2e-5
    flow=a[a[:,29]>0]
    frame=np.diff(flow[:,0],prepend=0)*.001
    assert np.allclose(np.cumsum(frame*(flow[:,25+axis]-flow[:,27+axis])),.012*flow[:,27+axis],atol=3e-6)
for i,j in [(13,23),(14,24),(19,21),(20,22),(25,27),(26,28)]:
    pair=(flow if i>=25 else a)[:,[i,j]]
    z=np.std(np.diff(pair,axis=0),axis=0)
    print(i,'step SD change %',round(100*(z[1]/z[0]-1),2))
pairs=np.loadtxt('logs/filter_pairs.csv',delimiter=',',skiprows=1).reshape(4,96,2,18,15)
assert (pairs[...,1:4]==pairs[0,...,1:4]).all()
assert np.isfinite(pairs).all()
print('gate',np.sum((pairs[...,4:6].max(-1)<=50)&(pairs[...,7]<5),axis=(1,2,3)))
assert ff.count_frames_and_secs('logs/review.mp4')[0]==751
