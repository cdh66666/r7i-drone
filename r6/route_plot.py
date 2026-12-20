import numpy as np
from matplotlib import pyplot as plt
plt.rcParams.update({'font.family':'Microsoft YaHei','font.size':11})
fig,axes=plt.subplots(3,1,sharex=True,layout='constrained',figsize=(11,6))
t=np.arange(7501)/500
def pulse(x):return np.clip(2*x,0,1)-np.clip(2*(x-2.5),0,1)
r=np.cumsum(.2*(pulse(t-2)-pulse(t-8)))
axes[0].plot(t,r,'--',color='black',label='目标')
for j,c in enumerate(['#ba6628','#007d78']):
    a=np.loadtxt('logs/routeA%d.csv'%j,delimiter=',')
    print(j,a[:,1].max(),a[-1,1:5],np.max(abs(a[:,30]-500)),np.max(abs(a[:,5:7])))
    for ax,y in zip(axes,[a[:,1],a[:,30],a[:,5]]):
        ax.plot(t,y,color=c,label=['原版','方案 A'][j])
axes[0].legend(ncol=3)
axes[0].set_title('R7i    /    25 cm 往返与停车    ·    机体真值    /    闭环仿真',loc='left')
for ax,y in zip(axes,['横向位置 (mm)','高度 (mm)','横滚 (°)']):
    ax.set_ylabel(y)
    ax.grid(alpha=.2)
    for x in [5,11]:ax.axvline(x,color='#555555',ls=':')
axes[2].set_xlabel('时间 (s)      ·      虚线标出水平指令归零时刻')
fig.savefig('logs/routeA.png',dpi=110)
