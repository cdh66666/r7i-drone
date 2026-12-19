"""Independent distance, pair integrity and no-disturbance checks."""
import numpy as np
import json
from pathlib import Path
import imageio_ffmpeg as ff
def read(tag,n,configs,seeds):
    a=np.loadtxt('logs/drive_'+tag+'.csv',delimiter=',',skiprows=1).reshape(n,configs,len(seeds),2,18,16)
    assert np.isfinite(a).all()
    assert (a[...,0]==np.arange(n)[:,None,None,None,None]).all()
    assert (a[...,1:8]==a[0,...,1:8]).all()
    assert (a[...,5]==np.array(list(seeds))[:,None,None]).all()
    assert (a[...,6]==np.arange(2)[:,None]).all()
    assert (a[...,7]==np.arange(1,19)).all()
    return a
a=read('pair',4,1,range(6000,6096))[:,0]
b=read('stress',2,6,range(7100,7112))
d=read('diagnosis',8,1,range(7200,7224))[:,0]
assert (d[7,:,:,6,8:14]==0).all()
assert (a[...,13]==0).all()
assert (b[1,4,...,8]!=b[1,5,...,8]).any()
assert (b[1,0,...,8]!=b[1,1,...,8]).any()
for m in (0,1):
    sub=a[:,:,m]
    print('model',m,'shorter',int((sub[3,:,:,8]<sub[0,:,:,8]).sum()),'passed',(sub[:,:,:,8:10].max((1,3))<=50).sum(1))
    print('path/est/error/peak medians',np.median(sub[...,8:12],axis=(1,2)).round(2))
    print('worst',sub[...,8:10].max((1,2)).round(2))
print('stress path max',b[...,8].max((2,3,4)).round(2))
print('diagnostic medians',np.median(d[:,:,1,6,8],axis=1).round(2))
p=json.loads(Path('logs/drive.json').read_text())
assert p['test_rmse']<p['static_test_rmse']
for j in (0,3):
    t=np.loadtxt('logs/drive%d.csv'%j,delimiter=',')
    assert np.array_equal(t[:,0],np.arange(0,15001,2))
    assert (t[:,9:]>0).all() and np.isfinite(t).all()
    length=np.linalg.norm(np.diff(t[:,1:3],axis=0),axis=1)
    assert np.allclose(length,np.diff(t[:,7]),atol=2e-8)
    print(j,'max10s',np.convolve(length,np.ones(5000),'valid').max(),'peak',np.linalg.norm(t[:,1:3],axis=1).max())
assert ff.count_frames_and_secs('logs/drive.mp4')[0]==376
