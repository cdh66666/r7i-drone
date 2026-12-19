"""50 fps IMU comparison. Only rotor disks are exposure-averaged."""
from r6_movie import m,g,p,f,gl,font,Rotation,Image,ImageDraw,ff,np,grey,white,gold,mint
from scipy.signal import butter,sosfilt
data=[np.loadtxt('logs/imu%d.csv'%j,delimiter=',') for j in (3,4)]
body=g.vertex_array(p,[(g.buffer(m[m[:,-1]==0]),'3f 3f 3f 1f','v','n','c','prop')])
disk=g.program(vertex_shader="""#version 330
in vec2 point;in vec2 hub;uniform mat3 rot;uniform vec2 xy;out vec2 q;
void main(){q=point;vec3 v=rot*vec3(point+hub,0.45);v.xy+=xy;gl_Position=vec4(v.x/135,v.y/97.5,-v.z/180,1);}
""",fragment_shader="""#version 330
in vec2 q;out vec4 color;
void main(){float r=length(q);if(r>38.)discard;
float alpha=clamp(4./max(1.,r),.10,1.);
color=vec4(.23,.31,.36,alpha+(r>37.4?.18:0.));}""")
pv=np.array([[x,y,u,v] for u in (-47,47) for v in (-47,47) for x,y in [(-38,-38),(38,-38),(38,38),(38,38),(-38,38),(-38,-38)]],dtype='f')
rotors=g.vertex_array(disk,[(g.buffer(pv),'2f 2f','point','hub')])
g.enable(gl.BLEND)
g.blend_func=gl.SRC_ALPHA,gl.ONE_MINUS_SRC_ALPHA
view=Rotation.from_euler('zx',[158,-44],degrees=True)
def text(x,y,s,n=19,c=white,b=False):
    d.text((x,y),s,font=font(n,b),fill=c,anchor='lm')
base=Image.new('RGB',(1280,768),'#091523')
d=ImageDraw.Draw(base)
text(28,42,'R7i   /   悬停与抖动对照',30,white,True)
text(418,44,'142.9 g    ·    模拟 IMU    /    工况 07    /    种子 1115',18,grey)
text(786,118,'机体轨迹',23,white,True)
text(948,120,'v3 原版',18,gold,True);text(1080,120,'v4 融合',18,mint,True)
cx,cy=1100,312
for i in range(-6,7):
    x=cx+i*50;y=cy+i*50
    if 780<x<1248:d.line((x,151,x,470),'#48718c' if not i else '#203950')
    if 151<y<470:d.line((780,y,1248,y),'#48718c' if not i else '#203950')
d.ellipse((cx-37.5,cy-37.5,cx+37.5,cy+37.5),outline=white,width=2)
text(788,490,'白圈半径 5 mm    /    起点固定',16,grey)
for y,label in [(539,'最大偏移'),(589,'最差 10 秒'),(640,'高频角速度')]:text(786,y,label,18,grey)
text(787,709,'目标    偏移 < 5 mm    ·    路程 ≤ 50 mm',18,white)
text(30,563,'横滚角速度  /  10 Hz 高通',19,white)
text(558,563,'± 50 °/s',17,grey)
d.line((30,664,744,664),'#3a566c')
summ=[]
for a,color in zip(data,[gold,mint]):
    high=sosfilt(butter(2,10,'highpass',fs=500,output='sos'),a[:,17:19],axis=0)
    d.line([(30+714*i/7500,664-1.4*r) for i,r in enumerate(high[:,0])],color,1)
    arc=a[5000:,7]-a[:-5000,7]
    summ.append((np.maximum.accumulate(np.linalg.norm(a[:,1:3],axis=1)),np.maximum.accumulate(arc),np.sqrt(np.cumsum(np.sum(high[250:]**2,axis=1))/np.arange(1,len(high)-249))))
text(30,741,'0 s',15,grey);text(703,741,'15 s',15,grey)
def frame(i):
    global d
    out=base.copy()
    a=data[1][i]
    mat=(view*Rotation.from_euler('xy',[-a[6],a[5]],degrees=True)).as_matrix()
    dx,dy,_=view.apply([a[1],-a[2],0])
    for sh in (p,disk):
        sh['rot'].write(mat.T.astype('f').tobytes());sh['xy'].value=(-10+dx,dy)
    f.clear(.805,.86,.90,1);body.render();rotors.render()
    b=Image.frombytes('RGB',f.size,f.read(components=3)).transpose(Image.Transpose.FLIP_TOP_BOTTOM).resize((720,520),Image.Resampling.LANCZOS)
    out.paste(b.crop((0,45,720,496)),(24,84))
    d=ImageDraw.Draw(out)
    text(41,109,'v4   /   固定镜头，桨盘曝光示意',17,'#294159',True)
    text(42,511,f'横滚 {a[5]:+.2f}°    俯仰 {a[6]:+.2f}°',17,'#294159')
    text(1046,43,f'{i/500:05.2f}  /  15.00 s',23,white,True)
    d.line((29,75,29+1221*i/7500,75),mint,3)
    d.line((30+714*i/7500,585,30+714*i/7500,731),white,2)
    for k,c in enumerate([gold,mint]):
        points=[(cx+x*7.5,cy-y*7.5) for x,y in data[k][:i+1:5,1:3]]
        x,y=points[-1];d.line(points,c,3);d.ellipse((x-5,y-5,x+5,y+5),c,white)
        peak,path,rate=summ[k];xx=940+k*149
        text(xx,539,f'{peak[i]:.1f} mm',20,c,True)
        text(xx,589,f'{path[i-5000]:.1f} mm' if i>=5000 else '未满 10 s',20,c,True)
        text(xx,640,f'{rate[i-250]:.1f} °/s' if i>=250 else '—',20,c,True)
    return out
if __name__=='__main__':
 frame(7500).save('logs/fusion.png')
 vid=ff.write_frames('logs/fusion.mp4',(1280,768),fps=50,codec='libx264',quality=8,output_params=['-movflags','+faststart'])
 vid.send(None)
 for i in range(0,7501,10):vid.send(frame(i).tobytes())
 vid.close()
