import numpy as np
from scipy.signal import butter,sosfilt,welch
from pathlib import Path
import json
from imageio_ffmpeg import count_frames_and_secs
x=np.loadtxt('logs/imu_pairs.csv',delimiter=',',skiprows=1).reshape(3,96,2,18,15)
assert np.isfinite(x).all() and (x[...,1:4]==x[0,...,1:4]).all()
assert (x[...,1]==np.arange(8300,8396)[:,None,None]).all() and (x[...,2]==np.arange(2)[:,None]).all()
assert (x[...,3]==np.arange(1,19)).all()
assert not x[...,9].any()
out={}
for i in (3,4):
    t=np.loadtxt('logs/imu%d.csv'%i,delimiter=',')
    assert np.array_equal(t[:,0],np.arange(0,15001,2))
    if i==3:assert np.allclose(t[:,:13],np.loadtxt('logs/drive3.csv',delimiter=','))
    dist=np.linalg.norm(np.diff(t[:,1:3],axis=0),axis=1)
    assert np.allclose(dist,np.diff(t[:,7]),atol=3e-9)
    w=np.convolve(dist,np.ones(5000),'valid')
    rate=t[:,17:19]
    hp=sosfilt(butter(2,10,'highpass',fs=500,output='sos'),rate,axis=0)[250:]
    f,s=welch(rate,fs=500,nperseg=1000,axis=0)
    out[str(i)]=dict(peak_mm=np.linalg.norm(t[:,1:3],axis=1).max(),path_mm=w.max(),hp10_dps=np.mean((hp**2).sum(1))**.5,welch_10_100_dps=(s[(f>=10)&(f<=100)].sum()*.5)**.5)
    print(i,out[str(i)])
assert count_frames_and_secs('logs/fusion.mp4')[0]==751
for v in range(3):
    for m in range(2):
        a=x[v,:,m]
        ok=(a[:,:,4:6].max(2)<=50)&(a[:,:,7]<5)
        print(v,m,'path,peak,hp',np.median(a[:,:,[4,7,13]],axis=(0,1)), 'pass',ok.sum())
Path('logs/verify4.json').write_text(json.dumps(out,indent=2)+'\n')
