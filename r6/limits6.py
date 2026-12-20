"""Conditional estimation and motion budgets. No controller or camera."""
import numpy as np
from pathlib import Path
import json
flow=np.loadtxt('logs/fiveblocks.txt')
blocks=(np.rint(flow[:,2:4])*flow[:,5,None]/900).reshape(-1,25,2).sum(axis=1)
R=np.cov(blocks.T)
# State in mm, mm/s, mm/s²: position, velocity, constant bias, OU drift,
# and displacement since the last optical observation.
dt=.002
A=np.eye(5)
A[3,3]=.996
A[1,2:4]=-dt
A[0,1]=A[4,1]=dt
A[0,2:4]=A[4,2:4]=-.5*dt**2
B=np.array([.5*dt**2,dt,0,0,.5*dt**2])
Q=65**2*np.outer(B,B)
Q[3,3]=.6**2
M=np.linalg.matrix_power(A,250)
W=np.zeros_like(Q)
for _ in range(250):W=A@W@A.T+Q
def estimate(scale,initial_bias=25):
    variances=[]
    for variance in np.linalg.eigvalsh(R)*scale**2:
        P=np.diag([0.,0.,initial_bias**2,0.,0.])
        series=[]
        for _ in range(30):
            P=M@P@M.T+W
            P-=np.outer(P[:,4],P[4,:])/(P[4,4]+variance)
            P[4,:]=P[:,4]=0
            series.append(P[0,0])
        variances.append(series)
    return np.sqrt(np.sum(variances,axis=0))
def full_frames(hold=None,scale=1):
    # Retain all 25 displacements in each block and both axes' covariance.
    x=(np.rint(flow[:,2:4])*flow[:,5,None]/900).reshape(-1,50)
    ids=flow[::25,0]
    V=np.cov(x.T)*scale**2
    test=V
    if hold is not None:
        V=np.cov(x[ids!=hold].T)
        test=np.cov(x[ids==hold].T)
    AA=np.kron(np.eye(2),np.linalg.matrix_power(A,10))
    w=Q*0
    for _ in range(10):w=A@w@A.T+Q
    ww=np.kron(np.eye(2),w)
    P=np.diag([0.,0.,625.,0.,0.]*2)
    result=[]
    extra=P*0
    H=np.eye(10)
    obs=[]
    for j in range(25):
        H=AA@H
        obs.extend(H[[4,9]])
        H[[4,9]]=0
    for _ in range(30):
        for j in range(25):
            S=np.zeros((len(P)+2,len(P)+2))
            S[:10,:10]=AA@P[:10,:10]@AA.T+ww
            S[:10,10:-2]=AA@P[:10,10:]
            S[10:-2,:10]=S[:10,10:-2].T
            S[10:-2,10:-2]=P[10:,10:]
            S[[-2,-1]]=S[[4,9]]
            S[:,[-2,-1]]=S[:,[4,9]]
            S[[4,9]]=0
            S[:,[4,9]]=0
            P=S
        K=np.linalg.solve(P[10:,10:]+V,P[10:,:10]).T
        P=P[:10,:10]-K@P[10:,:10]
        F=H-K@obs
        extra=F@extra@F.T+K@(test-V)@K.T
        result.append(float(np.sqrt(P[0,0]+P[5,5]+extra[0,0]+extra[5,5])))
    return result
def projected_motion():
    # Periodic, single five-second disturbance template repeated twice.
    # Exact advance knowledge, ideal angle tracking, no torque disturbances.
    a=np.loadtxt('logs/cal-train.txt')[:,2:]*1.1
    a-=a.mean(axis=0)
    freq=np.fft.rfftfreq(len(a),dt)
    omega=2j*np.pi*freq[:,None]
    spec=np.fft.rfft(a,axis=0)
    inv=lambda z:np.fft.irfft(z,n=len(a),axis=0)
    norm=lambda x:np.linalg.norm(x,axis=1)
    rows=[]
    for cutoff in [0,1,2,3,4,5,8,10,20]:
        cancel=spec*(freq[:,None]<=cutoff)
        vel=(spec-cancel)/(.25+omega)
        pos=inv(vel/np.where(omega==0,1,omega))
        rate=inv(omega*cancel)/9.80665*180/np.pi
        rows.append([cutoff,2*dt*norm(inv(vel)).sum()*1000,norm(pos-pos[0]).max()*1000,np.sqrt(np.mean(norm(rate)**2))])
    return rows
if __name__=='__main__':
    results=dict(block_cov_mm2=R.tolist(),frame_ms=flow[:,1].mean(),
        rms_mm={str(s):estimate(s).tolist() for s in [1,.5,.25]},
        known_bias_mm=estimate(1,0).tolist(),ideal_motion=projected_motion(),frames=full_frames())
    results['held']=[full_frames(k) for k in range(5)]
    results['half']=full_frames(scale=.5)
    print('frames',results['frames'][9::10],results['half'][9::10])
    print(np.array(results['held'])[:,9::10])
    Path('logs/limits6.json').write_text(json.dumps(results,indent=2))
    print(R,results['frame_ms'])
    for s in [1,.5,.25]:print(s,estimate(s)[[9,19,29]])
    print('known bias',estimate(1,0)[[9,19,29]])
    print(np.round(results['ideal_motion'],3))
