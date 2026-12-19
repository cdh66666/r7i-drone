import numpy as np
from pathlib import Path
import csv
rows=list(csv.reader(open('logs/paired.csv')))[1:]
a=np.array([r[1:] for r in rows],float).reshape(2,96,2,18,9)
assert np.array_equal(a[0,...,:3],a[1,...,:3])
for m in range(2):
    x=a[:,:,m,:,3:]
    print('model',m,'improved',np.sum(x[1,:,:,0]<x[0,:,:,0]),'passed',np.sum((x[:,:,:,:2].max((1,3))<=50),axis=1))
    print('by case',np.median(x[:,:,:,0],axis=1).round(1))
    print('rms error by case',np.median(x[:,:,:,2],axis=1).round(1))
for j,name in enumerate(['r6','v2']):
    t=np.loadtxt('logs/'+name+'_trace.csv',delimiter=',')
    x=t[5000:,7:]-t[:-5000,7:]
    assert np.allclose(x.max(0),a[j,79,1,6,3:5])
    assert np.allclose(np.linalg.norm(np.diff(t[:,1:3],axis=0),axis=1).sum(),t[-1,7])
    print(name,x.max(0),x.argmax(0),np.linalg.norm(t[:,1:3],axis=1).max(),np.sqrt(np.mean(np.sum((t[:,1:3]-t[:,3:5])**2,axis=1))))
