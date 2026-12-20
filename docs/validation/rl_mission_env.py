"""R7i mission RL lab.

The environment is deliberately independent from firmware. It is a small
model-free policy search over a 2-D plant with flow/IMU delay, bias, drops,
gusts, and a docking contact window. CEM is used as the policy optimizer,
which keeps the experiment runnable on this machine without PyTorch.
"""
from __future__ import annotations
from pathlib import Path
import csv, json, math, statistics
import numpy as np
import matplotlib.pyplot as plt

ROOT=Path(__file__).parent
DT=.02
T=20.0
N=int(T/DT)
KU=9.81*math.pi/180

MISSIONS=('hover','circle','out_return','dock')

def mission_target(kind,t):
    if kind=='hover': return np.array([0.,0.])
    if kind=='circle':
        w=2*math.pi/10
        return np.array([.25*math.cos(w*t),.25*math.sin(w*t)])
    if kind in ('out_return','dock'):
        if t<5:return np.array([.55*t/5,0.])
        if t<10:return np.array([.55,0.])
        if t<15:return np.array([.55*(1-(t-10)/5),0.])
        return np.array([0.,0.])
    return np.zeros(2)

class Mission:
    def __init__(self,seed,kind):
        r=np.random.default_rng(seed)
        self.seed=seed;self.kind=kind
        self.bias=r.normal(0,.002,2)
        self.noise=r.uniform(.001,.004)
        self.delay=int(r.integers(1,4))
        self.gust_t=float(r.uniform(3,13))
        self.gust=r.normal(0,.04,2)
        self.drop=float(r.uniform(0,.08))

def rollout(theta,m,trace=False):
    # theta has kp, kv, bias_gain, phase_gain, max_acc, deadband.
    kp,kv,kb,kphase,maxa,dead=theta
    rng=np.random.default_rng(m.seed)
    p=np.zeros(2);v=np.zeros(2);estp=np.zeros(2);estv=np.zeros(2)
    flow=np.zeros(2);queue=[np.zeros(2) for _ in range(m.delay)]
    cost=0;path=0;maxerr=0;contact=0;hist=[]
    for k in range(N):
        t=k*DT;target=mission_target(m.kind,t)
        err=target-p
        # plant with first-order attitude/motor delay
        gust=m.gust if m.gust_t<t<m.gust_t+1.1 else np.zeros(2)
        acc=np.zeros(2)
        if k>0:acc=(v-(hist[-1][5] if hist else v))/DT
        v+=((acc+gust)-.28*v)*DT
        p+=v*DT
        path+=np.linalg.norm(v)*DT
        maxerr=max(maxerr,float(np.linalg.norm(err)))
        measured=v+m.bias+rng.normal(0,m.noise,2)
        if rng.random()<m.drop:measured[:]=np.nan
        queue.append(measured); meas=queue.pop(0)
        if np.all(np.isfinite(meas)):
            flow+=(meas-flow)*DT/.10
            estv+=(flow-estv)*DT/.14
        else:
            estv*=math.exp(-DT/.12)
        estp+=estv*DT
        e=target-estp
        u=kp*e-kv*estv-kb*(estv-flow)
        u+=kphase*np.array([-math.sin(t*.6),math.cos(t*.6)]) if m.kind=='circle' else 0
        if np.linalg.norm(e)<dead and np.linalg.norm(estv)<.02:u*=.25
        u=np.clip(u,-maxa,maxa)
        # actuator response
        if k>=m.delay:
            p+=u*DT*DT*.45
        dock=(m.kind=='dock' and t>18 and np.linalg.norm(p)<.035 and np.linalg.norm(v)<.04)
        if dock:contact+=1
        cost+=float(np.dot(e,e))*DT+0.02*float(np.dot(u,u))*DT
        if trace:hist.append([t,*p,*target,*estp,*estv,*u])
    end=float(np.linalg.norm(p))
    if m.kind=='dock' and contact<20:cost+=2.
    if m.kind=='out_return':cost+=3*end
    return dict(cost=cost,max_error_mm=maxerr*1000,path_mm=path*1000,
                end_error_mm=end*1000,contact_frames=contact,
                trace=np.array(hist) if trace else None)

def evaluate(theta,missions):
    rows=[rollout(theta,m) for m in missions]
    return (statistics.mean(r['cost'] for r in rows)
            +.003*statistics.mean(r['max_error_mm'] for r in rows)
            +.001*statistics.mean(r['path_mm'] for r in rows))

def cem(seed=20261220):
    rng=np.random.default_rng(seed)
    missions=[Mission(7000+i,MISSIONS[i%4]) for i in range(8)]
    mean=np.array([.9,2.2,.2,.15,.25,.015])
    std=np.array([.5,.8,.25,.18,.12,.008])
    history=[]
    for it in range(8):
        samples=rng.normal(mean,std,size=(16,6))
        samples[:,0:4]=np.maximum(samples[:,0:4],0)
        samples[:,4]=np.clip(samples[:,4],.05,.5)
        samples[:,5]=np.clip(samples[:,5],.001,.05)
        scores=np.array([evaluate(x,missions) for x in samples])
        elite=samples[np.argsort(scores)[:4]]
        mean=.65*mean+.35*elite.mean(0)
        std=np.maximum(.08,.7*std)
        history.append(float(scores.min()))
    return mean,history

def main():
    baseline=np.array([.9,2.2,.2,.15,.25,.015])
    trained,learning=cem()
    missions=[Mission(9100+i,MISSIONS[i%4]) for i in range(64)]
    rows=[]
    for label,theta in [('baseline',baseline),('rl_candidate',trained)]:
        for m in missions:
            r=rollout(theta,m)
            rows.append([label,m.seed,m.kind,*theta,r['max_error_mm'],r['path_mm'],r['end_error_mm'],r['contact_frames']])
    with (ROOT/'rl-mission-results.csv').open('w',newline='') as f:
        w=csv.writer(f,lineterminator='\n')
        w.writerow('controller seed mission kp kv kb phase max_acc deadband max_error_mm path_mm end_error_mm contact_frames'.split())
        w.writerows(rows)
    summary={}
    for label in ('baseline','rl_candidate'):
        rr=[x for x in rows if x[0]==label]
        summary[label]=dict(max_error_mm=float(np.median([x[9] for x in rr])),
                            path_mm=float(np.median([x[10] for x in rr])),
                            end_error_mm=float(np.median([x[11] for x in rr])),
                            dock_success=int(sum(x[2]=='dock' and x[12]>=20 for x in rr)),
                            return_success=int(sum(x[2]=='out_return' and x[11]<50 for x in rr)))
    (ROOT/'rl-mission-summary.json').write_text(json.dumps({'theta':trained.tolist(),'learning':learning,'summary':summary},indent=2),encoding='utf8')
    fig,ax=plt.subplots(2,2,figsize=(12,7.2),facecolor='#f5f8fb')
    fig.subplots_adjust(left=.08,right=.95,bottom=.12,top=.82,hspace=.55,wspace=.28)
    ink='#15344c';gray='#536c80';orange='#b65a2e';teal='#007b76'
    fig.text(.055,.93,'R7i / 强化学习任务环境',fontsize=21,weight='bold',color=ink)
    fig.text(.057,.883,'悬停 · 画圆 · 出去/返航 · 自动停靠 · 128 个扰动任务',fontsize=11,color=gray)
    for i,(label,col) in enumerate([('baseline',orange),('rl_candidate',teal)]):
        rr=[x for x in rows if x[0]==label]
        ax[0,0].hist([x[8] for x in rr],bins=22,alpha=.45,color=col,label=label)
        ax[0,1].scatter([x[9] for x in rr],[x[10] for x in rr],s=12,alpha=.35,color=col,label=label)
    ax[0,0].axvline(5,color=gray,ls=':');ax[0,0].set_title('任务最大误差 / mm',loc='left',color=ink)
    ax[0,0].legend(frameon=False)
    ax[0,1].axvline(50,color=gray,ls=':');ax[0,1].axhline(5,color=gray,ls=':')
    ax[0,1].set_title('累计路程 vs 末端误差',loc='left',color=ink)
    ax[0,1].set_xlabel('累计路程 / mm');ax[0,1].set_ylabel('末端误差 / mm')
    for i,(label,col) in enumerate([('baseline',orange),('rl_candidate',teal)]):
        tr=rollout(baseline if label=='baseline' else trained,Mission(9101,'out_return'),True)['trace']
        ax[1,0].plot(tr[:,0],tr[:,1],color=col,label=label)
        ax[1,0].plot(tr[:,0],tr[:,2],color=col,ls='--',alpha=.5)
    ax[1,0].set_title('出去再返航：真值轨迹',loc='left',color=ink)
    ax[1,0].set_xlabel('时间 / s');ax[1,0].set_ylabel('X / m');ax[1,0].legend(frameon=False)
    ax[1,1].plot(learning,color=teal,lw=2);ax[1,1].set_title('策略训练收敛曲线',loc='left',color=ink)
    ax[1,1].set_xlabel('训练轮次');ax[1,1].set_ylabel('代价')
    for a in ax.flat:
        a.grid(color='#e4ebf0');a.set_axisbelow(True)
        for s in a.spines.values():s.set_visible(False)
    fig.savefig(ROOT/'rl-mission-dashboard.png',dpi=150)
    print(json.dumps({'theta':trained.tolist(),'summary':summary},ensure_ascii=False))

if __name__=='__main__':main()
