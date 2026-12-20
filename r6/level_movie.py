"""Local comparison with user-selected Flow deck reference. Do not distribute the third-party footage."""
from movie4 import *
import subprocess
from pathlib import Path

def air(a,heading=180,offset=(0,0)):
    # World +Z up. Looking down 10 degrees towards the front of the R6.
    look=Rotation.from_euler('zx',[heading,-80],degrees=True)
    rot=(look*Rotation.from_euler('xy',[-a[6],a[5]],degrees=True)).as_matrix()
    for shader in (p,disk):
        shader['rot'].write(rot.T.astype('f').tobytes())
        shader['xy'].value=offset
    f.clear(0,0,0,0)
    body.render();rotors.render()
    pic=Image.frombytes('RGBA',f.size,f.read(components=4)).transpose(Image.Transpose.FLIP_TOP_BOTTOM)
    return pic.crop((110,110,610,410) if pic.width==720 else (220,220,1220,820)).resize((248,149),Image.Resampling.LANCZOS)

if __name__=='__main__' and '--check' in __import__('sys').argv:
    out=Image.new('RGB',(496,149),'#303435')
    for j in range(2):
        a=air([0]*7,j*180)
        out.paste(a,(248*j,0),a)
    out.save('logs/front_check.png')
    exit()

from scipy.signal import sosfiltfilt
import sys
fourth='--a4' in sys.argv
third='--a3' in sys.argv or fourth
if third:
    # 2x supersampling for the 248px sprite.
    f=g.simple_framebuffer((720,520),components=4)
    f.use()
src=Path('../../r7i-monitor/logs/bitcraze-720.mp4')
dest=Path('../../r7i-monitor/logs/PlanA2.mp4')
if third:dest=dest.with_name('R7i-A3-review.mp4')
if fourth:dest=dest.with_name('R7i-A4-review.mp4')
ref=np.frombuffer(subprocess.check_output(['ffmpeg','-v','error','-ss','38.28','-i',str(src),
    '-frames:v','100','-f','rawvideo','-pix_fmt','rgb24','-']),np.uint8).reshape(100,720,1280,3)
basepath='logs/a3_' if third else 'logs/level_'
if fourth:basepath='logs/a4_'
hold,stop,snap=[[np.loadtxt(f'{basepath}{key}{j}.csv',delimiter=',') for j in range(2)] for key in ('hold','stop','snap')]
for group,previous in [(hold,'level_hold1' if third else 'planA1'),(stop,'level_stop1' if third else 'routeA1')]:
    if fourth:
        prev='a3_hold1' if group is hold else 'a3_stop1'
        assert np.allclose(group[0][:,:3],np.loadtxt('logs/'+prev+'.csv',delimiter=',')[:,:3],atol=.001,rtol=0)
    else:assert np.array_equal(group[0][:,:34],np.loadtxt('logs/'+previous+'.csv',delimiter=',')[:,:34])
back=np.zeros((720,1280,3))
back[:224]=[233,245,244];back[224:260]=[164,139,84]
back[260:]=[36,40,41]
rng=np.random.default_rng(48)
back+=rng.normal(0,3,(720,1280,1))
back=Image.fromarray(np.clip(back,0,255).astype('uint8'))
bd=ImageDraw.Draw(back)
for k in range(4):
    bd.line((0,283+54*k*k,1280,283+54*k*k),'#202426',2)
for j in range(-4,5):
    bd.line((640+133*j,260,640+405*j,720),'#202426',2)
bd.rounded_rectangle((1029,68,1082,135),6,'#f7f8f5','#d5dedc',2)
for y in (88,115):
    bd.ellipse((1044,y-10,1066,y+10),outline='#bec8ca',width=2)
    for x in (1051,1059):bd.ellipse((x-2,y-2,x+2,y+2),'#7c8384')
px=248/1000*1440/270
def scene(a):
    # The observer is facing the nose. Positive X is screen left.
    x=640-a[1]*px
    y=360+px*(.174*a[2]-.985*(a[30]-500))
    pic=air(a,offset=((x-round(x))/px,(round(y)-y)/px))
    bg=back.copy()
    bg.paste(pic,(round(x)-124,round(y)-74),pic)
    return bg
def label(x,y,s,size=23,c=white,b=False,anchor='lm'):
    d.text((x,y),s,font=font(size,b),anchor=anchor,fill=c)
def curve(x,y,w,h,values,lo,hi,i,color):
    k=w/(len(values)-1)
    yy=y+(hi-values)*h/(hi-lo)
    d.rectangle((x,y,x+w,y+h),'#112439')
    d.line((x,y+h*hi/(hi-lo),x+w,y+h*hi/(hi-lo)),'#46647e')
    pts=[(x+k*j,float(q)) for j,q in enumerate(yy)]
    d.line(pts,'#40546b',2)
    d.line(pts[:i+1],color,3)
    if part in (2,3):
        for s in [5,11]:d.line((x+s*w/15,y,x+s*w/15,y+h),'#ffb566',2)
    u,v=pts[i];d.line((u,y,u,y+h),white,1);d.ellipse((u-5,v-5,u+5,v+5),color)

def render(section,n):
    global d,part
    part=section
    out=Image.new('RGB',(1920,1080),'#091523')
    d=ImageDraw.Draw(out)
    title=['同视角悬停    /    实拍与仿真','松杆悬停    /    左右摇摆','25 cm 往返    /    松杆刹停','25 cm 往返    /    突然松杆','悬停传感器    /    横向通道'][part]
    label(32,46,f'0{part+1}     {title}',33,white,True)
    label(975,45,'R7i    ·    142.9 g    ·    光流 + IMU + 测距',23,grey)
    duration=4 if not part else 15
    label(1888,46,f'{n/25:05.2f}  /  {duration}.00 s',26,white,True,'rm')
    d.line((33,81,33+1855*n/(duration*25),81),mint,3)
    for j,x in enumerate((32,974)):
        real=not part and not j
        color=mint if j else gold
        ds=(hold,hold,stop,snap,hold)[part][j]
        i=n*20
        a=ds[i]
        if part==4:
            label(x,122,f'A{3+j}     机体真值与估计    /    仿真',26,color,True)
            for row,(name,c1,c2,span,unit) in enumerate([
                 ('横向位置   真值 / 估计',1,3,30,'mm'),('光流速度   补偿后 / 滤波后',25,27,.15,'m/s'),
                 ('横向比力   原始 / 滤波后',13,23,.9,'m/s²'),('陀螺仪   原始 / 滤波后',19,21,45,'°/s'),
                 ('高度   真值 / 估计',30,31,12,'mm')]):
                y=175+row*164
                label(x,y,name,21,white)
                label(x+904,y,f'{a[c1]:+.3f}    /    {a[c2]:+.3f}   {unit}',20,color,False,'rm')
                yy=y+80
                d.rectangle((x,yy-50,x+905,yy+50),'#112439')
                d.line((x,yy,x+905,yy),'#46647e')
                for c,cc in ((c1,'#a6b6cd'),(c2,color)):
                    z=ds[::5,c]-(500 if row==4 else 0)
                    d.line(list(zip(np.linspace(x,x+905,len(z)),yy-np.clip(z/span,-1,1)*49)),cc,2)
                u=x+905*i/7500
                d.line((u,yy-50,u,yy+50),white,2)
            continue
        image=Image.fromarray(ref[n]) if real else scene(a)
        out.paste(image.resize((912,513),Image.Resampling.LANCZOS),(x,143))
        version=1+int(third)+int(fourth)+j
        label(x,115,'Crazyflie 2.0    /    Bitcraze 实拍' if real else f'R7i    /    A{version} '+('新版仿真' if j else '上版仿真'),25,color,True)
        label(x+911,115,'Flow deck     38.28–42.28 s' if real else f'横滚 {a[5]:+.2f}°    俯仰 {a[6]:+.2f}°    高度 {a[30]:.1f} mm',20,grey,False,'rm')
        if part<2:
            # Fixed ROI. No stabilization, recentering, or attitude interpolation.
            out.paste(image.crop((438,274,842,446)).resize((505,215),Image.Resampling.BICUBIC),(x,686))
            label(x,931,'中心固定放大    × 1.75',20,grey)
            if not part:
                lines=(['原片 25 fps','轻微摆动保留','无姿态遥测'] if real else ['模拟机体真值',f'距起点  {np.linalg.norm(a[1:3]):.1f} mm',f'横滚  {a[5]:+.2f}°'])
                for k,s in enumerate(lines):label(x+555,720+65*k,s,25,color if k==0 else white,k==0)
            else:
                vals=ds[:,5]
                label(x+530,704,'横滚角    /    ± 4°',20,grey)
                curve(x+530,734,380,105,vals[::10],-4,4,i//10,color)
                band=sosfiltfilt(butter(2,[.3,3],fs=500,btype='bandpass',output='sos'),vals)
                label(x+530,877,f'慢摇  {band.std():.3f}°    峰值  {abs(vals).max():.2f}°',21,color,True)
                path=max(ds[5000:,7]-ds[:-5000,7])
                label(x+530,923,f'最差 10 秒路程  {path:.1f} mm',21,white)
        else:
            label(x,700,'横向速度    /    ± 160 mm/s',21,grey)
            speed=np.gradient(ds[:,1],.002)
            curve(x,730,911,125,speed[::10],-160,160,i//10,color)
            label(x,898,f'位置  {a[1]:+.1f} mm      速度  {speed[i]:+.1f} mm/s',22,white)
            dist=sum(np.abs(np.diff(ds[q:q+751,1])).sum() for q in (2500,5500))
            label(x,941,f'两次松杆后横向路程合计  {dist:.1f} mm',23,color,True)
    notes=['按机身可见宽度近似匹配正面视角。两机独立飞行，原片无法推算毫米级位移。',
           '同扰动、固定镜头、原速。新版横滚峰值减小，累计路程上升。白色游标指示当前时刻。',
           '橙线为速度指令归零时刻。每次统计随后 1.5 秒内的横向路程，含来回摆动。',
           '速度指令从 100 mm/s 瞬间归零。橙线后各统计 1.5 秒，横向路程包含刹停后的反向摆动。']
    if third:notes[1]='慢摇为 0.3–3 Hz 横滚角标准差。固定镜头、原速，白色游标指示当前时刻。'
    notes.append('灰线为斜线左侧信号，彩线为右侧信号。高度中线 500 mm。位置评分始终取机体真值。')
    label(32,1011,notes[part],23,white)
    label(32,1052,'R6 无护架    /    50 cm    /    种子 1115    /    机体未做画面防抖，桨盘为曝光示意',19,grey)
    return out

if __name__=='__main__':
    extra='--snap' in sys.argv
    if extra:dest=dest.with_name('A2-release.mp4')
    for q,n in ([(3,143)] if extra else [(0,37),(1,100),(2,143)]+([(4,140)] if fourth else [])):
        render(q,n).resize((960,540)).save(dest.with_name(f'planA{2+int(third)+int(fourth)}-{q}.png'))
    if '--preview' not in sys.argv:
        vid=ff.write_frames(str(dest),(1920,1080),fps=25,codec='libx264',quality=8,macro_block_size=1,
            output_params=['-movflags','+faststart','-threads','4','-preset','veryfast'])
        vid.send(None)
        for q,count in ([(3,375)] if extra else enumerate([100,375,375]+([375] if third else [])+([375] if fourth else []))):
            for n in range(count):vid.send(render(q,n).tobytes())
        vid.close()
