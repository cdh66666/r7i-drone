import json
import numpy as np
from pathlib import Path
import matplotlib.pyplot as plt
plt.rcParams.update({'font.family':'Microsoft YaHei','font.size':12,'axes.spines.top':False,'axes.spines.right':False,'axes.spines.left':False})
d=json.loads(Path('logs/limits6.json').read_text())
f,(a,b)=plt.subplots(1,2,figsize=(13,5.4))
f.subplots_adjust(left=.06,right=.97,top=.74,bottom=.23,wspace=.25)
f.text(.045,.89,'R7i  /  只用光流和 IMU 的悬停预算',fontsize=21,weight='bold')
f.text(.955,.9,'R6     142.9 g     0.50 m     条件推算',ha='right')
t=np.arange(1,31)/2
h=np.array(d['held'])
a.fill_between(t,h.min(0),h.max(0),color='#ecd6bd',label='轮流留出一份记录的范围')
a.plot(t,d['frames'],color='#155e99',lw=3,label='已知完整噪声协方差')
a.plot(t,d['half'],color='#00826e',lw=2,ls='--',label='假设光流残差减半')
a.axhline(5,color='#a03c27',ls=':')
a.set(xlim=(0,15),ylim=(0,30),xticks=[0,5,10,15],xlabel='时间（秒）')
a.set_title('位置估计误差 RMS（mm）',loc='left')
a.legend(fontsize=10,frameon=False,loc='upper left')
for y,c in [(9.5,'#155e99'),(4.79,'#00826e')]:a.text(14.9,y+1,f'{y:.1f}',color=c,ha='right')
v=np.array(d['ideal_motion'])[1:5,1]
b.bar(range(4),v,width=.52,color=['#b76c36','#157b84','#157b84','#157b84'])
for i,y in enumerate(v):b.text(i,y+2,f'{y:.1f}',ha='center')
b.axhline(50,color='#a03c27',ls=':')
b.text(3.5,52,'目标 50 mm',ha='right',color='#a03c27')
b.set(xticks=range(4),xticklabels=['1 Hz','2 Hz','3 Hz','4 Hz'],ylim=(0,80),xlabel='假设可完全抵消的扰动频率上限')
b.set_title('理想扰动抵消后的 10 秒路程（mm）',loc='left')
for ax in [a,b]:
    ax.grid(axis='y',alpha=.18)
    ax.set_axisbelow(True)
f.text(.045,.045,'左图为估计误差，5 mm 虚线仅供对照。右图假设预知扰动且姿态无延迟。两图均不能作为实飞或闭环验收。',fontsize=11)
f.savefig('logs/limits6.png',dpi=115)
