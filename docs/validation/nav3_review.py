"""Generate the incident review from the original 74-column recording."""
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import font_manager
root=Path(__file__).resolve().parent
log=root/'rc12-nav3-flight.csv'
x=np.genfromtxt(log,skip_header=1,names=True,delimiter=',').view(np.recarray)
assert len(x)==9550 and np.all(np.diff(x.logTick)==1) and len(x.dtype.names)==74
assert np.all(np.diff(x.ms)>0)
t=(x.ms-x.ms[0])/1000
hands=(x.rangeMm>350)&(x.stR==0)&(x.stP==0)&(x.stY==0)
def longest(mask):
    pairs=np.flatnonzero(np.diff(np.r_[False,mask,False])).reshape(-1,2)
    a,b=max(pairs,key=lambda pair:t[pair[1]-1]-t[pair[0]])
    return slice(a,b)
z=longest(hands)
qualified=longest(hands&(x.rangeMm>400)&(x.rangeMm<600)&(x.age<250)&
                  (x.cmd==533)&(x.fq>=25)&(x.chirpR==0)&(x.chirpP==0))
d=np.hypot(x.px,x.py)
j=z.start+np.argmax(d[z])
print('hands-off',t[z][0],t[z][-1],'peak',d[j],t[j],'Qmin',min(x.fq[z]))
print('qualifying',t[qualified][0],t[qualified][-1],'span',np.ptp(t[qualified]))
print('long gaps ms',x.age[:-1][(np.diff(x.age)<0)&(x.age[:-1]>900)],x.age[-1])
print('duplicate refresh',t[:-1][(np.diff(x.age)<-100)&(np.diff(x.seq)==0)])
print('median roll,pitch',np.median(x.roll[z]),np.median(x.pitch[z]))
print('last motor rpm',*[x[k][-1] for k in ['rpm1','rpm2','rpm3','rpm4']])
for f in ('Microsoft YaHei','Noto Sans CJK SC','SimHei'):
    if any(a.name==f for a in font_manager.fontManager.ttflist):
        plt.rcParams['font.family']=f;break
plt.rcParams.update({'axes.unicode_minus':False,'font.size':10})
ink='#163048';blue='#006e93';red='#be4322';gray='#536b7b'
fig=plt.figure(figsize=(12,7.2),facecolor='#f6f8fa')
fig.text(.057,.924,'R7i   /   掉落前的 20.68 秒',size=21,weight='bold',color=ink)
fig.text(.057,.876,'nav3  实机黑匣子     ·     9,550 帧     ·     时间从解锁记录开始     ·     未记录停桨请求来源和撞地过程',size=11,color=gray)
gs=fig.add_gridspec(2,2,width_ratios=[1.5,1],bottom=.165,top=.78,left=.081,right=.955,hspace=.58,wspace=.23)
def style(ax,title):
    ax.set_title(title,loc='left',pad=13,fontsize=13,color=ink,weight='bold')
    ax.grid(color='#e8edf1');ax.set_axisbelow(True)
    for s in ax.spines.values():s.set_visible(False)
    ax.tick_params(colors=gray,length=0,pad=6)
def timeaxis(ax):
    ax.set_xlim(0,20.68);ax.set_xticks([0,4,8,12,16,20])
    ax.axvspan(t[-1]-1.584,t[-1],color='#ffe6df',zorder=0)
a=fig.add_subplot(gs[0,0]);style(a,'距离上次收到杆量的时间  /  秒');timeaxis(a)
a.fill_between(t,x.age/1000,color=blue,alpha=.24);a.plot(t,x.age/1000,color=blue,lw=1)
a.set_ylim(0,1.82);a.set_yticks([0,.5,1,1.5])
a.axhline(1.5,color=red,ls='--',lw=1)
a.text(1,1.58,'旧页面回传过期阈值 1.5 秒（计时起点不同）',color=red,fontsize=9)
a.text(20.52,1.61,'1.584 秒',color=red,ha='right',weight='bold')
b=fig.add_subplot(gs[1,0]);style(b,'记录结束时仍有高度和电机输出');timeaxis(b)
b.plot(t,np.where(x.rangeMm>0,x.rangeMm,np.nan),color=blue,label='下视测距  mm')
b.plot(t,x.altEst,color='#8396a5',label='融合高度  mm')
b.plot(t,x.thr,color=red,lw=1.1,label='油门输出  0–1000')
b.set_ylim(-20,950);b.set_xlabel('记录时间  /  秒',color=gray)
b.legend(loc='upper left',ncol=3,fontsize=8,frameon=False)
c=fig.add_subplot(gs[:,1]);style(c,'松杆段机载估计轨迹  /  毫米')
c.set_aspect('equal');c.set_xlim(-185,115);c.set_ylim(-150,150)
c.plot(x.px[z],x.py[z],lw=2,color=blue)
c.scatter(0,0,c=ink,s=32);c.annotate('起飞原点',(0,0),(7,-14),color=ink)
c.scatter(x.px[j],x.py[j],c=red,s=45,zorder=4)
c.annotate('距原点 150 mm',(x.px[j],x.py[j]),(-160,-70),arrowprops={'arrowstyle':'->','color':red},color=red)
c.text(-168,128,'约 13.09 秒   ·   光流 Q ≥ 114',color=gray)
c.text(-168,-134,'无独立定位，实际轨迹未知',color=gray)
fig.text(.057,.061,'末帧    下视 492 mm      融合 323 mm      油门 637      最低电机转速 14,970 rpm      电池 3.643 V',color=ink,fontsize=11,weight='bold')
fig.savefig(root/'nav3-review.png',dpi=145)
