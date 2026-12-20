import numpy as np
from scipy.signal import butter,sosfiltfilt
from pathlib import Path
def slow(x):
    return sosfiltfilt(butter(2,[.3,3],btype='bandpass',fs=500,output='sos'),x,axis=-1).std(axis=-1)
def load(name):return np.loadtxt('logs/'+name+'.csv',delimiter=',',skiprows=1)
bins=np.fromfile('logs/roll_a4.bin',dtype='<f8').reshape(2,192,7501)
roll=slow(bins)
np.savetxt('logs/a4_roll.csv',roll.T,delimiter=',',fmt='%.8f',header='A3,A4',comments='')
print('roll',np.median(roll,1),sum(roll[1]<roll[0]))
for name in ('hold','stop','snap'):
    a,b=[np.loadtxt(f'logs/a4_{name}{j}.csv',delimiter=',') for j in range(2)]
    old=np.loadtxt(f'logs/a3_{name}1.csv',delimiter=',')
    assert np.allclose(a[:,:3],old[:,:3],atol=.001,rtol=0)
    for d in a,b:
        print(name,*(round(x,3) for x in [slow(d[:,5]),abs(d[:,5]).max(),max(d[5000:,7]-d[:-5000,7]),
              np.linalg.norm(d[:,1:3],axis=1).max(),sum(np.abs(np.diff(d[q:q+751,1])).sum() for q in (2500,5500))]))
    rows=load('a4_'+name).reshape(2,192,-1)
    oldrows=load('a3_'+name).reshape(2,32,3,6,-1)[1]
    assert np.array_equal(oldrows[:,0, :,4:],oldrows[:,1,:,4:]) and np.array_equal(oldrows[:,0,:,4:],oldrows[:,2,:,4:])
    assert np.allclose(rows[0,:,8],oldrows[:,1,:,4].ravel(),atol=.001,rtol=0)
    assert np.isfinite(rows).all() and np.array_equal(rows[0,:,:4],rows[1,:,:4])
    if name=='hold':print('pass',((rows[:,:,8]<=50)&(rows[:,:,9]<5)).sum(1))
    print('wins',(rows[1,:,8:]<rows[0,:,8:]).sum(0))
