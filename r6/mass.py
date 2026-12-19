"""SI units. Small-angle inverse dynamics, independent of the controller."""
import numpy as np
import json
from pathlib import Path
m,cell=.1429,.065
g=9.80665
r,length,z=.0105,.070,.033
arm=.047
trace=np.loadtxt('logs/r6_trace.csv',delimiter=',')
assert trace.shape==(7501,9) and np.all(np.diff(trace[:,0])==2)
a=np.deg2rad(trace[:,5:7])
acc=np.gradient(np.gradient(a,.002,axis=0),.002,axis=0)
# Residual assembly approximated by a centered thin square, z=0.
cg=z*cell/m
base=cell*(z-cg)**2+(m-cell)*cg**2
icell=cell*np.array([r*r/2,(3*r*r+length*length)/12])
force=m*g/np.cos(a).prod(axis=1)
# Corner positions in CAD order: left front, right front, left rear, right rear.
mix=arm*np.array([[1,-1,1,-1],[1,1,-1,-1]])
rows=[]
for side in [.070,.094,.120]:
    inertia=base+icell+(m-cell)*side**2/12
    torque=acc*inertia
    thrust=force[:,None]/4+torque@mix/(4*arm**2)
    assert np.allclose(thrust.sum(1),force) and np.allclose(thrust@mix.T,torque)
    rows.append(dict(side_mm=side*1000,I_roll_pitch_kgm2=inertia.tolist(),min_N=float(thrust.min()),max_N=float(thrust.max())))
    if side==.094:
        np.savetxt('logs/thrust.csv',np.c_[trace[:,0],thrust],delimiter=',',header='ms,FL_N,FR_N,RL_N,RR_N',comments='',fmt='%.8f')
info=dict(total_g=142.9,cell_g=65,cell_model='EVE INR21700/50PL',cg_z_mm=cg*1000,hover_N=m*g,per_motor_N=m*g/4,scenarios=rows)
Path('mass.json').write_text(json.dumps(info,indent=2)+'\n')
print(info)
