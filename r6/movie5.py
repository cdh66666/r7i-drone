import os
plan=os.getenv('R6_VIDEO_A')=='1'
name='logs/planA' if plan else 'logs/audit5'
os.environ['REVIEW_TRACE']='logs/planA1.csv' if plan else 'logs/audit2.csv'
from review_movie import *
old=np.loadtxt('logs/planA0.csv' if plan else 'logs/audit0.csv',delimiter=',')
if not plan:assert np.array_equal(old[:,:30],np.loadtxt('logs/review1.csv',delimiter=','))
assert np.array_equal(old[:,0],t[:,0]) and np.any(old[:,9:13]!=t[:,9:13])
def metrics(a):
    dist=np.linalg.norm(a[:,1:3],axis=1)
    arc=np.r_[0,np.cumsum(np.linalg.norm(np.diff(a[:,1:3],axis=0),axis=1))]
    assert np.max(abs(arc-a[:,7]))<.001
    h=sosfilt(butter(2,10,'highpass',fs=500,output='sos'),a[:,17:19],axis=0)[250:]
    return [np.maximum.accumulate(dist),np.maximum.accumulate(arc[5000:]-arc[:-5000]),
            np.sqrt(np.cumsum(np.sum(h*h,axis=1))/np.arange(1,len(h)+1)),
            np.sqrt(np.cumsum(np.sum((a[:,1:3]-a[:,3:5])**2,axis=1))/np.arange(1,len(a)+1))]
stats=list(map(metrics,[old,t]))
def draw(i):
    out=render(i)
    pen=ImageDraw.Draw(out)
    pen.rectangle((0,0,936,1079),'#091523')
    def label(x,y,s,n=21,c=white,b=False,anchor='lm'):
        pen.text((x,y),s,font=font(n,b),fill=c,anchor=anchor)
    label(28,46,'R7i   /   定点悬停',31,white,True)
    label(395,47,'R6    ·    142.9 g    ·    50 cm    ·    闭环仿真    /    1115',20,light)
    pen.line((28,82,28+880*i/7500,82),green,3)
    label(28,122,'01    原版  /  光流 + IMU',23,orange,True)
    label(478,122,'02    方案 A   /   光流 + IMU + 测距' if plan else '02    新版  /  加模拟前摄标记',23,green,True)
    label(30,443,'机体真值',20,green,True)
    label(152,443,'位置估计',20,blue,True)
    label(299,443,'白圈半径 5 mm    ·    每格 5 mm    ·    固定镜头与比例',19,light)
    label(30,804,'机体最大偏移',19,light)
    label(30,852,'最差 10 秒路程',19,light)
    label(30,900,'角速度 >10 Hz',19,light)
    label(30,948,'估计误差 RMS',19,light)
    for j,a in enumerate([old,t]):
        left=25+450*j
        z=a[i]
        mat=(view*Rotation.from_euler('xy',[-z[6],z[5]],degrees=True)).as_matrix()
        dx,dy,_=view.apply([z[1],-z[2],0])
        for sh in (p,disk):
            sh['rot'].write(mat.T.astype('f').tobytes())
            sh['xy'].value=(-10+dx,dy)
        f.clear(.805,.86,.90,1);body.render();rotors.render()
        im=Image.frombytes('RGB',f.size,f.read(components=3)).transpose(Image.Transpose.FLIP_TOP_BOTTOM)
        out.paste(im.crop((0,96,1440,956)).resize((432,258),Image.Resampling.BILINEAR),(left,151))
        if plan:
            label(left+8,169,f'横滚 {z[5]:+.2f}°    俯仰 {z[6]:+.2f}°    高 {z[30]:.1f} mm',16,'#223950',True)
        x,y=left+260,599
        pen.rectangle((left,473,left+432,725),'#0f2235')
        for k in range(-7,5):
            c='#375873' if not k else '#203950'
            pen.line((x+k*35,473,x+k*35,725),c)
            if abs(k)<4:pen.line((left,y+k*35,left+432,y+k*35),c)
        pen.ellipse((x-35,y-35,x+35,y+35),outline=white,width=2)
        for ch,c in [(3,blue),(1,green)]:
            pts=[(x+7*u,y-7*v) for u,v in a[:i+1:5,ch:ch+2]]
            pen.line(pts,c,2)
            u,v=pts[-1];pen.ellipse((u-5,v-5,u+5,v+5),c,white)
        label(left,751,f'真值 ({z[1]:+.1f}, {z[2]:+.1f})',18,green)
        label(left+215,751,f'估计 ({z[3]:+.1f}, {z[4]:+.1f})',18,blue)
        for k,(series,delay,unit) in enumerate(zip(stats[j],[0,5000,250,0],['mm','mm','°/s','mm'])):
            s=f'{series[i-delay]:.2f} {unit}' if i>=delay else '—'
            label(left+395,804+48*k,s,23,green if j else orange,True,'rm')
    label(28,1007,'目标    最大偏移 < 5 mm    /    连续 10 秒路程 ≤ 50 mm',21)
    label(28,1049,'右侧为方案 A 模拟信号   ·   无前摄   ·   画面显示水平运动与姿态，高度见读数' if plan else '右侧为新版模拟信号    ·    前摄 25 Hz，延迟 38 ms    ·    桨盘为曝光示意',18,light)
    return out
draw(7500).save(name+'.png')
vid=ff.write_frames(name+'.mp4',(1920,1080),fps=50,codec='libx264',quality=8,macro_block_size=1,output_params=['-movflags','+faststart','-threads','4','-preset','veryfast'])
vid.send(None)
for i in range(0,7501,10):vid.send(draw(i).tobytes())
vid.close()
