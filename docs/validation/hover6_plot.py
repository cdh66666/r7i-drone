"""Render matched R6 one-axis hover trials; charts show simulated ground truth."""
from pathlib import Path
import csv,statistics
import matplotlib
matplotlib.use('Agg')
from matplotlib import pyplot as plt,font_manager
import numpy as np
folder=Path(__file__).parent
for font in ('Microsoft YaHei','Noto Sans CJK SC','SimHei'):
    if any(f.name==font for f in font_manager.fontManager.ttflist):
        plt.rcParams['font.family']=font
        break
plt.rcParams['axes.unicode_minus']=False
records=list(csv.DictReader((folder/'hover6-paired.csv').open()))
assert len(records)==1536
def median(version,case,key):
    vals=[float(r[key]) for r in records if r['case']==case and r['version']==version]
    assert len(vals)==96
    return statistics.median(vals)
ink='#142f48'; gray='#4b637a'; colors=['#ae5a2d','#007875']
fig,ax=plt.subplots(2,2,figsize=(11.2,6.8),facecolor='#f4f8fb',
                    gridspec_kw={'width_ratios':[1.45,1]})
fig.subplots_adjust(left=.09,right=.947,bottom=.16,top=.775,hspace=.55,wspace=.28)
fig.text(.055,.919,'R7i   /   松杆后的 10 秒',fontsize=20,color=ink,weight='bold')
fig.text(.056,.86,'142.9 g 单轴闭环仿真    ·    以模拟真值计分    ·    每个工况 96 对    ·    没有实飞对照',fontsize=11,color=gray)
for i,lab in enumerate(['nav5','nav6 / 6a']):
    fig.text(.718+i*.099,.928,'━  '+lab,weight='bold',fontsize=12,color=colors[i])
for r,(case,title) in enumerate([('level','无附加偏差'),('trim','假设有 1.35° 水平偏差')]):
    a,b=ax[r]
    for c in [a,b]:
        c.grid(axis='y' if c==a else 'x',color='#e3eaf0');c.set_axisbelow(True)
        for edge in c.spines.values():edge.set_visible(False)
        c.tick_params(colors=gray,length=0,pad=5)
    a.set_title(title+'   /   横向位置（毫米）',fontsize=12,weight='bold',loc='left',pad=10,color=ink)
    a.set_xlim(0,10);a.axhline(0,color='#abbaca',lw=.7)
    b.set_title('10 秒累计路程中位数（毫米）',fontsize=12,weight='bold',loc='left',pad=10,color=ink)
    b.set_yticks([1,0],['nav5','nav6']);b.set_ylim(-.6,1.6)
    b.set_xlim(0,60 if not r else 215)
    b.axvline(50,ls=':',color=gray,lw=1)
    for i,v in enumerate(('nav5','nav6')):
        raw=np.genfromtxt(folder/f'hover6-{v}-{case}.csv',names=True,delimiter=',')
        a.plot(raw['ms']/1000,raw['x_mm'],color=colors[i],lw=2.1)
        val=median(v,case,'path_mm')
        b.barh(1-i,val,height=.43,color=colors[i])
        b.text(val+b.get_xlim()[1]*.02,1-i,f'{val:.1f}',va='center',weight='bold',color=ink)
ax[1,0].set_xlabel('时间（秒）',color=gray)
fig.text(.055,.051,'左图为同一噪声样本和 14 ms 电机延迟。右图虚线表示 50 mm 目标。普通悬停两项同时通过的比例仍为 10/96。',color=gray)
fig.savefig(folder/'hover6-comparison.png',dpi=145)
