"""Separate plant truth and estimate in two independent offline tests."""
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib import font_manager
import numpy as np
from pathlib import Path
root=Path(__file__).parent
for font in ('Microsoft YaHei','Noto Sans CJK SC','SimHei'):
    if any(f.name==font for f in font_manager.fontManager.ttflist):
        plt.rcParams['font.family']=font
        break
plt.rcParams.update({'axes.unicode_minus':False,'font.size':10})
ink='#122f46';blue='#006c88';red='#b84923';gray='#486379'
fig,axs=plt.subplots(2,1,figsize=(10.6,6.9),facecolor='#f5f8fa')
fig.subplots_adjust(left=.095,right=.945,bottom=.145,top=.785,hspace=.62)
fig.text(.057,.92,'R7i    /    失联后，飞机做什么？',size=20,weight='bold',color=ink)
fig.text(.06,.867,'离线闭环仿真    ·    两项独立试验    ·    没有在事故机上执行',color=gray,fontsize=11)
def setup(ax,title):
    ax.set_title(title,loc='left',color=ink,pad=12,size=12,weight='bold')
    ax.grid(color='#e4ebf1');ax.set_axisbelow(True)
    for s in ax.spines.values():s.set_visible(False)
    ax.tick_params(colors=gray,length=0,pad=6)
    ax.axvspan(0,5,fc='#e1eef5',zorder=-1)
    ax.axvline(5,color=gray,ls=':',lw=1.2)
    ax.set_xticks(range(10));ax.set_xlim(0,9.1)
a,b=axs
setup(a,'候选固件   /   链路恢复后继续定高，超时且无可信起点则缓降')
data=np.genfromtxt(root/'nav5-hold.csv',names=True,delimiter=',')
for case,col,ls in [(15,blue,'-'),(14,red,'--')]:
    y=data[data['case']==case]
    a.plot(y['ms']/1000,y['true_mm']/10,color=col,lw=2.4,ls=ls)
a.set_ylim(-2,60);a.set_ylabel('离地高度（厘米）',color=gray)
a.text(5.6,51,'1.584 秒后恢复通信',color=blue)
a.text(6.7,19,'持续失联，受控下降',color=red)
a.text(1.05,20,'等待重连  /  最长 5 秒',color=gray)
setup(b,'仅仿真返航   /   光流速度假设偏低 4 毫米每秒，机载位置与真值分离')
x=np.genfromtxt(root/'nav5-bias-4.csv',names=True,delimiter=',')
t=x['ms']/1000-3.5
for col,k in ((blue,'estimate_mm'),(red,'true_mm')):
    b.plot(t,x[k]/10,lw=2.3,color=col)
    b.scatter(t[-1],x[k][-1]/10,c=col,s=23,zorder=3)
b.set_ylim(-3,45);b.set_ylabel('距起点（厘米）',color=gray)
b.text(1.5,39,'模拟机真实位置',color=red)
b.text(1.5,27,'光流融合估计',color=blue)
b.text(5.18,39,'实验返航开始',color=ink)
b.text(5.38,8.5,f"实际还差 {x['true_mm'][-1]:.1f} mm",color=red)
b.text(5.38,2,f"估计还差 {x['estimate_mm'][-1]:.1f} mm",color=blue)
b.set_xlabel('距失联时间（秒）',color=gray)
fig.text(.06,.035,'下图为单轴实验示例。返航控制只能读取机载估计，模拟真值只用于验收。',color=gray)
fig.savefig(root/'nav5-comparison.png',dpi=150)
