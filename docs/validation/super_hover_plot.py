"""Re-render the super-hover dashboard from the saved 240-case CSV."""
from pathlib import Path
import csv,json,statistics
import matplotlib
matplotlib.use('Agg')
from matplotlib import pyplot as plt,font_manager
import numpy as np
ROOT=Path(__file__).parent
for f in ('Microsoft YaHei','Microsoft YaHei UI','SimHei','Noto Sans CJK SC'):
    if any(x.name==f for x in font_manager.fontManager.ttflist):
        plt.rcParams['font.family']=f
        break
plt.rcParams['axes.unicode_minus']=False
rows=list(csv.DictReader((ROOT/'super-hover-results.csv').open()))
base=[r for r in rows if r['controller']=='nav6-baseline']
opt=[r for r in rows if r['controller']=='super-candidate']
assert len(base)==len(opt)==240
def vals(a,k):return np.array([float(x[k]) for x in a])
fig,ax=plt.subplots(2,2,figsize=(12,7.4),facecolor='#f5f8fb')
fig.subplots_adjust(left=.08,right=.95,bottom=.12,top=.82,hspace=.55,wspace=.27)
ink='#15344c';gray='#536c80';orange='#b65a2e';teal='#007b76'
fig.text(.055,.93,'R7i / 超级悬停仿真验收地图',fontsize=21,weight='bold',color=ink)
fig.text(.057,.883,'240 个扰动场景 · 142.9 g · 流速偏置、量化噪声、掉帧、姿态偏差、通信延迟',fontsize=11,color=gray)
ax[0,0].hist(vals(base,'max_dev_mm'),bins=24,alpha=.45,label='nav6 基线',color=orange)
ax[0,0].hist(vals(opt,'max_dev_mm'),bins=24,alpha=.45,label='super 候选',color=teal)
ax[0,0].axvline(5,color=gray,ls=':');ax[0,0].set_title('最大偏移分布 / mm',loc='left',color=ink)
ax[0,0].set_xlabel('最大偏移 / mm');ax[0,0].legend(frameon=False)
for dat,col,label in [(base,orange,'nav6 基线'),(opt,teal,'super 候选')]:
    ax[0,1].scatter(vals(dat,'path_mm'),vals(dat,'max_dev_mm'),s=12,alpha=.35,color=col,label=label)
ax[0,1].axvline(50,color=gray,ls=':');ax[0,1].axhline(5,color=gray,ls=':')
ax[0,1].set_title('10 秒累计路程 vs 最大偏移',loc='left',color=ink)
ax[0,1].set_xlabel('累计路程 / mm');ax[0,1].set_ylabel('最大偏移 / mm');ax[0,1].legend(frameon=False)
incident=np.genfromtxt(ROOT/'rc12-nav3-flight.csv',names=True,skip_header=1,delimiter=',')
tt=(incident['ms']-incident['ms'][0])/1000
mask=(tt>=2.847)&(tt<=15.933)
ax[1,0].plot(tt[mask],incident['px'][mask],color='#006c88',lw=1.8,label='实机黑匣子 px')
ax[1,0].plot(tt[mask],incident['py'][mask],color='#b65a2e',lw=1.8,label='实机黑匣子 py')
ax[1,0].axhline(0,color=gray,lw=.7)
ax[1,0].set_title('实机掉落前松杆段 / 机载位置估计',loc='left',color=ink)
ax[1,0].set_xlabel('记录时间 / s');ax[1,0].set_ylabel('位置 / mm');ax[1,0].legend(frameon=False,fontsize=8)
ax[1,1].axis('off')
sb=json.loads((ROOT/'super-hover-summary.json').read_text())
txt=(f"优化候选参数\nkp={sb['gains']['kp']:.2f}  kv={sb['gains']['kv']:.2f}  "
     f"ki={sb['gains']['ki']:.2f}  kb={sb['gains']['kb']:.2f}\n"
     f"tilt ≤ {sb['gains']['tilt_limit']:.1f}°\n\n"
     f"基线中位最大偏移 {sb['summary']['nav6-baseline']['max_dev_mm']:.1f} mm\n"
     f"候选中位最大偏移 {sb['summary']['super-candidate']['max_dev_mm']:.1f} mm\n\n"
     f"联合通过 {sb['summary']['nav6-baseline']['pass_joint']}/240 → "
     f"{sb['summary']['super-candidate']['pass_joint']}/240\n\n"
     "红点在右上象限表示仍未满足验收。\n候选尚未接入实机固件。")
ax[1,1].text(.03,.95,txt,va='top',fontsize=13,color=ink,
             bbox={'boxstyle':'round,pad=.7','fc':'#eaf2f5','ec':'#d5e1e7'})
for a in ax.flat:
    a.grid(color='#e4ebf0');a.set_axisbelow(True)
    for s in a.spines.values():s.set_visible(False)
fig.savefig(ROOT/'super-hover-dashboard.png',dpi=150)
print(ROOT/'super-hover-dashboard.png')
