"""Run the original inverse filter against the simulation and public odometry."""
import numpy as np
from scipy.ndimage import gaussian_filter1d as smooth
import json
from pathlib import Path
dt=.002
def inv(pos,angle,s=55):
    v=np.gradient(smooth(pos*.001,s,axis=0),dt,axis=0)/.89
    a=np.gradient(v,dt,axis=0)+.25*v-9.81*np.sin(np.deg2rad(smooth(angle,s,axis=0)))
    return a-a.mean(0)
def rms(x):
    return float(np.mean(np.sum(x[200:-200]**2,axis=1))**.5)
def audit(t):
    x,e,ang=t[:,1:3],t[:,3:5],t[:,5:7]
    clean=inv(x,ang)
    measured=inv(np.round(e),ang)
    return dict(truth_input=rms(clean),observer_input=rms(measured),position_error_contribution=rms(measured-clean),rounding_only=rms(inv(np.round(x),ang)-clean),correlation=float(np.corrcoef(clean[200:-200].ravel(),measured[200:-200].ravel())[0,1]))
results={}
for v in (0,1):
    results['no_force_'+str(v)]=audit(np.loadtxt('logs/null_force%d.csv'%v,delimiter=','))
for v in (0,3):
    results[str(v)]=audit(np.loadtxt('logs/drive%d.csv'%v,delimiter=','))
d=np.genfromtxt('../docs/validation/v12.39-r-blackbox-verified.csv',delimiter=',',skip_header=2)
t=np.arange(243000,273000,2)
col=lambda j:np.interp(t,d[:,0],d[:,j])
p=np.stack([col(46),col(47)],axis=1)
a=np.stack([col(2),col(3)],axis=1)
results['public_width_ms']={str(2*s):rms(inv(p,a,s)) for s in [40,55,75]}
results['public_one_mm_step']=rms(inv(p+(t[:,None]>=258000)*np.array([1,0]),a)-inv(p,a))
print(results)
Path('logs/force_audit.json').write_text(json.dumps(results,indent=2)+'\n')
