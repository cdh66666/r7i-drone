"""Front view of the firmware horizontal-loop bench at actual playback speed."""
from pathlib import Path
from movie4 import (g, p, disk, body, rotors, Rotation, Image, ImageDraw, font,
                    np, white, grey, mint, gold, ff)

fb=g.simple_framebuffer((720,520),components=4)
fb.use()
view=Rotation.from_euler('zx',[180,-80],degrees=True)
summary=np.genfromtxt('logs/coupled12.csv',delimiter=',',names=True)
source=Path('logs')
dest=source/'rc12.mp4'
def drone(angle,scale):
    orientation=(view*Rotation.from_euler('y',angle,degrees=True)).as_matrix()
    for sh in (p,disk):
        sh['rot'].write(orientation.T.astype('f').tobytes())
        sh['xy'].value=(0,0)
    fb.clear(0,0,0,0)
    body.render()
    rotors.render()
    pic=Image.frombytes('RGBA',fb.size,fb.read(components=4)).transpose(Image.Transpose.FLIP_TOP_BOTTOM)
    return pic.resize((round(270*scale),round(195*scale)),Image.Resampling.LANCZOS)

def render(route,i):
    im=Image.new('RGB',(1600,900),'#0a1522')
    d=ImageDraw.Draw(im)
    def text(x,y,s,size=20,color=white,strong=False,anchor='lm'):
        d.text((x,y),s,font=font(size,strong),fill=color,anchor=anchor)
    name=['从 2° 倾斜回正','低速平移后松杆','键盘全杆后松杆'][route]
    text(34,43,f'0{route+1}   /   {name}',31,white,True)
    text(600,43,'R7i    ·    固件水平环闭环仿真    /    固定高度 50 cm',22,grey)
    text(1565,43,f'{i/50:.2f}   /   10.00 s',24,white,True,'rm')
    d.line((34,80,1566,80),'#304258',3)
    d.line((34,80,34+1532*i/500,80),mint,3)
    for j,(x,color) in enumerate([(34,gold),(816,mint)]):
        a=traces[j]
        row=a[i]
        stats=metrics[j]
        text(x,118,f'rc{11+j}   '+('原版' if not j else '重构候选'),25,color,True)
        text(x+750,118,f'横滚 {row[4]:+.2f}°     速度 {row[3]:+.0f} mm/s',20,grey,False,'rm')
        scene=Image.new('RGB',(750,260),'#263138')
        s=ImageDraw.Draw(scene)
        s.rectangle((0,0,750,84),'#dce7e6')
        s.rectangle((0,85,750,94),'#af9360')
        scale=[1.65,1.42,.355][route]
        origin=[355,510,695][route]
        for k in range(-4,22):
            u=origin-k*100*scale
            s.line((u,95,u,260),'#34434a')
        s.line((origin,95,origin,260),'#95a4ad',2)
        cx=round(origin-row[1]*scale)
        drone_image=drone(row[4],scale)
        scene.paste(drone_image,(cx-drone_image.width//2,145-drone_image.height//2),drone_image)
        s.ellipse((cx-4,228,cx+4,236),color)
        im.paste(scene,(x,151))
        text(x,444,f'机体 {row[1]:+.1f} mm',21,color,True)
        text(x+246,444,f'估计 {row[2]:+.1f} mm',21)
        text(x+750,444,f'误差 {row[2]-row[1]:+.1f} mm',21,grey,False,'rm')
        for k,(title,idx,other) in enumerate([('横向位置   /   mm',1,2),('横滚角   /   °',4,5)]):
            y=485+134*k
            lo,hi=bounds[k]
            text(x,y,title,17,grey)
            text(x+750,y,'灰线为'+('估计位置' if not k else '目标横滚角'),17,grey,False,'rm')
            d.rectangle((x,y+19,x+750,y+111),'#122638')
            def yy(v):return y+111-92*(v-lo)/(hi-lo)
            d.line((x,yy(0),x+750,yy(0)),'#41566a')
            for column,c in [(other,'#8799ad'),(idx,color)]:
                d.line(list(zip(np.linspace(x,x+750,len(a)), yy(a[:,column]))),c,2)
            if route:d.line((x+225,y+19,x+225,y+111),'#ff9b5d',2)
            u=x+1.5*i
            d.line((u,y+19,u,y+111),white,2)
            v=yy(row[idx])
            d.ellipse((u-4,v-4,u+4,v+4),color)
        if route:
            text(x,767,f'松杆后 1.5 s     前冲 {stats["forward_mm"]:.1f} mm    回摆 {stats["reverse_mm"]:.1f} mm',22,color,True)
            text(x,807,f'角速度 RMS   {stats["post_rate_dps"]:.2f} °/s',19,white)
        else:
            text(x,767,f'10 s 累计路程   {stats["path_mm"]:.1f} mm',22,color,True)
            text(x,807,f'末 2 s 横滚 RMS   {stats["last2s_deg"]:.3f}°',19,white)
    text(34,865,'固定正面视角，原速。两侧同尺度，正 X 向画面左侧。'+
         ('橙线标出 3 s 松杆时刻。' if route else '起始带倾角，未用于静悬验收。'),19,grey)
    text(1565,865,'单轴模型    /    无实飞',19,grey,False,'rm')
    return im

if __name__=='__main__':
    vid=ff.write_frames(str(dest),(1600,900),fps=25,codec='libx264',quality=8,
                        macro_block_size=1,output_params=['-movflags','+faststart','-threads','4','-preset','veryfast'])
    vid.send(None)
    for route in (0,1,2):
        traces=[np.loadtxt(source/f'rc{revision}_route{route}.csv',delimiter=',',skiprows=1) for revision in (11,12)]
        metrics=summary[(summary['delay_ms']==14)&(summary['jitter']==1)&
                        (summary['integrated_rotation']==1)&(summary['moving']==route)]
        assert list(metrics['rc'])==[11,12]
        bounds=[]
        for cols in ([1,2],[4,5]):
            points=np.stack(traces)[:,:,cols]
            pad=np.ptp(points)*.08
            bounds.append((points.min()-pad,points.max()+pad))
        for i in range(0,500,2):
            im=render(route,i)
            if i==200:im.resize((960,540),Image.Resampling.LANCZOS).save(source/f'rc12-{route}.png')
            vid.send(im.tobytes())
    vid.close()
