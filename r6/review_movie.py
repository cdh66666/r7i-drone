"""Synchronized 1080p review. Each chart scrolls by ten simulation ticks per video frame."""
from movie4 import *
from scipy.signal import butter,sosfilt
import os
t=np.loadtxt(os.environ.get('REVIEW_TRACE','logs/review1.csv'),delimiter=',')
unfiltered=np.loadtxt('logs/review0.csv',delimiter=',')
blue='#86b9ff';orange='#ffac60';green='#47efd4';light='#b5c9da'
def write(x,y,s,n=22,c=white,b=False,anchor='lm'):
    d.text((x,y),s,font=font(n,b),fill=c,anchor=anchor)
base=Image.new('RGB',(1920,1080),'#091523')
d=ImageDraw.Draw(base)
write(40,51,'R7i   /   悬停与传感器滤波',36,white,True)
write(587,54,'R6    ·    142.9 g    /    闭环仿真',22,light)
write(974,50,'传感器对照',29,white,True)
write(1340,52,'滤波前',24,orange,True);write(1528,52,'滤波后',24,green,True)
d.line((942,100,942,1045),'#2b4257',2)
write(38,644,'水平位置',26,white,True)
write(217,645,'机体',21,green,True);write(299,645,'飞控估计',21,blue,True)
cx,cy,sc=370,817,11
for k in range(-7,4):
 x=cx+55*k;y=cy+55*k
 if 36<x<501:d.line((x,687,x,1016),'#476983' if not k else '#233e56')
 if 685<y<1016:d.line((35,y,502,y),'#476983' if not k else '#233e56')
d.ellipse((cx-55,cy-55,cx+55,cy+55),outline=white,width=2)
write(42,1041,'每格 5 mm    /    白圈为起点半径 5 mm',18,light)
write(549,644,'本次悬停',26,white,True)
for j,key in enumerate(['机体距起点','估计距起点','最大偏移','最差 10 秒路程','高频角速度']):
 write(548,713+60*j,key,22,light)
write(548,1026,'偏移 < 5 mm   ·   路程 ≤ 50 mm',20,light)
plots=[]
spec=[('横向比力 X','m/s²',13,23,.9,3),('纵向比力 Y','m/s²',14,24,.9,3),('横滚角速度','°/s',19,21,70,1),('俯仰角速度','°/s',20,22,70,1),('光流速度 X','mm/s',25,27,450,1),('光流速度 Y','mm/s',26,28,450,1)]
for j,(title,unit,raw,flt,limit,dec) in enumerate(spec):
    top=115+j*148
    write(977,top,title,24,white,True)
    write(1174,top,unit,20,light)
    write(980,top+39,'+'+str(limit),16,light)
    write(980,top+125,'−'+str(limit),16,light)
    strip=Image.new('RGB',(8340,99),'#0f2235')
    draw=ImageDraw.Draw(strip)
    draw.line((0,49,8339,49),'#415972')
    for x in range(830,8340,125):draw.line((x,0,x,99),'#233b51')
    unitScale=1000 if raw>=25 else 1
    for ch,color,w in [(raw,orange,2),(flt,green,2)]:
        vals=49-t[:,ch]*unitScale/limit*46
        xy=[(830+i,float(y)) for i,y in enumerate(vals)]
        if raw>=25:
            xy=[p for i,p in enumerate(xy) if i==0 or t[i,29] or i==7500]
            xy=[q for a,b in zip(xy,xy[1:]) for q in (a,(b[0],a[1]))]
        draw.line(xy,color,w)
    plots.append((strip,raw,flt,unitScale,dec,top))
write(977,1015,'最近 1.66 秒    ·    每小格 0.25 秒    ·    右端为当前时刻',19,light)
write(977,1051,'IMU  500 Hz    /    光流按新帧更新，已扣旋转项    /    全部为模拟信号',18,light)
peak=np.maximum.accumulate(np.linalg.norm(t[:,1:3],axis=1))
path=np.maximum.accumulate(t[5000:,7]-t[:-5000,7])
hp=sosfilt(butter(2,10,'highpass',fs=500,output='sos'),t[:,17:19],axis=0)[250:]
rates=np.sqrt(np.cumsum(np.sum(hp**2,axis=1))/np.arange(1,len(hp)+1))
def render(i):
    global d
    out=base.copy();d=ImageDraw.Draw(out)
    a=t[i]
    mat=(view*Rotation.from_euler('xy',[-a[6],a[5]],degrees=True)).as_matrix()
    dx,dy,_=view.apply([a[1],-a[2],0])
    for sh in (p,disk):
        sh['rot'].write(mat.T.astype('f').tobytes());sh['xy'].value=(-10+dx,dy)
    f.clear(.805,.86,.90,1);body.render();rotors.render()
    image=Image.frombytes('RGB',f.size,f.read(components=3)).transpose(Image.Transpose.FLIP_TOP_BOTTOM)
    out.paste(image.crop((0,96,1440,956)).resize((864,516),Image.Resampling.BILINEAR),(38,95))
    write(57,124,'固定视角    /    桨盘曝光示意',20,'#294159',True)
    write(58,586,f'横滚 {a[5]:+.2f}°    俯仰 {a[6]:+.2f}°',20,'#294159',True)
    write(877,586,f'均速 {a[9:13].mean():.0f} rpm',20,'#294159',True,'rm')
    write(1880,51,f'{i/500:05.2f} / 15.00 s',25,white,True,'rm')
    d.line((39,82,39+i/7500*1840,82),green,3)
    for ch,color in [(1,green),(3,blue)]:
        xy=[(cx+sc*xx,cy-sc*yy) for xx,yy in t[:i+1:5,ch:ch+2]]
        x,y=xy[-1];d.line(xy,color,3);d.ellipse((x-6,y-6,x+6,y+6),color,white,2)
    for j,(s,c) in enumerate([(f'{np.hypot(*a[1:3]):.1f} mm',green),(f'{np.hypot(*a[3:5]):.1f} mm',blue),(f'{peak[i]:.1f} mm',orange if peak[i]>=5 else white),(f'{path[i-5000]:.1f} mm' if i>=5000 else '未满 10 秒',orange if i>=5000 and path[i-5000]>50 else white),(f'{rates[i-250]:.2f} °/s' if i>=250 else '—',white)]):
        write(897,713+60*j,s,24,c,True,'rm')
    for strip,raw,flt,scale,dec,top in plots:
        out.paste(strip.crop((i,0,i+831,99)),(1047,top+32))
        for x,ch,c in [(1410,raw,orange),(1598,flt,green)]:
            val=a[ch]*scale
            write(x,top,f'{val:+.{dec}f}',25,c,True,'rm')
        segment=t[max(0,i-830):i+1]
        if raw>=25:segment=segment[segment[:,29]>0]
        if len(segment)>=10:
            delta=np.diff(segment[:,[raw,flt]],axis=0).std(0)
            if delta[0]>1e-8:
                change=(delta[1]/delta[0]-1)*100
                write(1876,top,f'帧差波动 {change:+.0f}%',20,light,False,'rm')
    return out
if __name__=='__main__':
    render(7500).save('logs/review.png')
    vid=ff.write_frames('logs/review.mp4',(1920,1080),fps=50,codec='libx264',quality=8,macro_block_size=1,output_params=['-movflags','+faststart','-threads','4','-preset','veryfast'])
    vid.send(None)
    for i in range(0,7501,10):vid.send(render(i).tobytes())
    vid.close()
