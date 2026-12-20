"""Cross-check the video samples against the full 500 Hz position traces."""
import numpy as np
from scipy.signal import butter,sosfiltfilt
for key in ('hold','stop','snap'):
    trials=np.loadtxt(f'logs/level_{key}.csv',delimiter=',',skiprows=1).reshape(2,576,-1)
    assert np.array_equal(trials[0,:,1:4],trials[1,:,1:4])
    assert np.isfinite(trials).all() and not trials[:,:,9].any()
    print(key,'paired wins', (trials[1]<trials[0]).sum(axis=0)[[4,7,13,17,18,19,20]])
    for j in (0,1):
        a=np.loadtxt(f'logs/level_{key}{j}.csv',delimiter=',')
        assert np.array_equal(a[:,0],np.arange(7501)*2)
        if j==0 and key!='snap':
            base='planA1' if key=='hold' else 'routeA1'
            assert np.array_equal(a,np.loadtxt('logs/'+base+'.csv',delimiter=','))
        arc=np.r_[0,np.cumsum(np.linalg.norm(np.diff(a[:,1:3],axis=0),axis=1))]
        assert np.max(abs(arc-a[:,7]))<.001
        tilt=sosfiltfilt(butter(2,[.3,3],btype='bandpass',fs=500,output='sos'),a[:,5])
        print(j,'roll band std, peak, 10 s, Z',np.round([tilt.std(),abs(a[:,5]).max(),
              (arc[5000:]-arc[:-5000]).max(),abs(a[:,30]-500).max()],4))
        if key!='hold':
            for start in [2500,5500]:
                x=a[start:start+751,1]
                print('release X, range, travel',np.round([x[0],x.min(),x.max(),np.abs(np.diff(x)).sum()],2))
