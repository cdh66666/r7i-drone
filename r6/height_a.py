"""A: vertical channel only. Same observer and imposed tilt for each controller."""
import math, random, json
from pathlib import Path
import numpy as np
from scipy.signal import butter,sosfilt
import matplotlib.pyplot as plt
fit=json.loads(Path('logs/drive.json').read_text())
rpm=fit['hover_rpm']
slope=np.mean(fit['rpm_per_unit'])/rpm
dt=.002
def sim(seed,ff,angle=10,lag=.05,delay=7):
    rng=random.Random(seed)
    z=est=500.
    speed=v=iz=iv=prev=0.
    motor=1.
    queue=[1.]*delay
    log=[]
    for i in range(7501):
        t=i*dt
        # Smooth bank / reverse bank / stop. No future attitude provided.
        bank=angle*sum(sign*math.sin(math.pi*(t-start)/2)**2 for sign,start in [(1,3),(-1,6),(1,10)] if start<t<start+2)
        c=math.cos(math.radians(bank))
        acc=9810*(motor**2*c-1)-.25*speed
        imu=prev+rng.gauss(0,70)+12
        prev=acc
        if i:
            v+=imu*dt
            est+=dt*v
        if i%20==0:
            obs=round(z/c+rng.gauss(0,4))*c
            diff=obs-est
            est+=.22*diff
            v+=.60*diff
        iz=np.clip(iz+(500-est)*1.11*dt,-180,180)
        ev=np.clip(2.63*(500-est)+iz,-500,500)-v
        iv=np.clip(iv+.23*ev*dt,-140,180)
        u=.55*ev+iv-.0075*imu
        if ff:
            u+=min(16,(1/math.sqrt(c)-1)/slope)
        u=round(np.clip(640+u,460,930))-640
        log.append((t,z,est,bank,u,motor*rpm))
        queue.append(1+slope*u)
        motor+=(queue.pop(0)-motor)*(1-math.exp(-dt/lag))
        speed+=dt*acc
        z+=dt*speed
    return np.array(log)
def metrics(a):
    e=a[:,1]-500
    hp=sosfilt(butter(2,10,'highpass',fs=500,output='sos'),e)
    return [-min(e),max(e),max(abs(e)),np.std(hp[500:]),np.std(np.diff(a[:,4]))]
if __name__=='__main__':
    assert np.array_equal(sim(1,0,0),sim(1,1,0))
    rows=[]
    for seed in range(8):
        for angle in (5,10,15):
            for lag,delay in ((.035,3),(.05,7),(.065,10)):
                for ff in (0,1):
                    a=sim(seed,ff,angle,lag,delay)
                    rows.append([seed,angle,lag,delay,ff,*metrics(a)])
    r=np.array(rows)
    np.savetxt('logs/height_a.csv',r,delimiter=',',fmt='%.8g',header='seed,deg,lag_s,delay_ticks,ff,drop_mm,rise_mm,peak_mm,hp10_mm,step_sd',comments='')
    print('median',np.median(r[::2,5:],0),np.median(r[1::2,5:],0),'better',sum(r[1::2,7]<r[::2,7]))
    plt.rcParams.update({'font.family':'Microsoft YaHei','font.size':12})
    fig,(ax,bx)=plt.subplots(2,1,figsize=(11,5),sharex=True,height_ratios=[3,1],layout='constrained')
    for j,color,label in [(0,'#cf632e','基础高度环'),(1,'#007d78','增加倾斜推力补偿')]:
        a=sim(0,j)
        print(label,metrics(a))
        ax.plot(a[:,0],a[:,1],color=color,label=label,lw=2)
    ax.axhline(500,color='#888888',ls='--',lw=1)
    ax.set_ylabel('机体高度 (mm)')
    ax.set_title('R7i   /   50 cm 定高     ·     仅垂直闭环仿真，横滚角为给定输入',loc='left')
    ax.legend(ncol=2,loc='lower left')
    bx.plot(a[:,0],a[:,3],color='#405970')
    bx.set(xlim=(0,15),xlabel='时间 (s)',ylabel='横滚 (°)')
    fig.savefig('logs/height_a.png',dpi=115)
