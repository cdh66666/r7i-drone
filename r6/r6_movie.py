from PIL import Image,ImageDraw,ImageFont
import numpy as np, moderngl as gl,imageio_ffmpeg as ff
from scipy.spatial.transform import Rotation
from functools import lru_cache
from pathlib import Path
t=np.loadtxt('logs/r6_trace.csv',delimiter=',')
import sys
drive='--drive' in sys.argv
compare='--compare' in sys.argv or drive
if compare:
 old=t
 t=np.loadtxt('logs/v2_trace.csv',delimiter=',')
 if drive:
    old=np.loadtxt('logs/drive0.csv',delimiter=',')
    full=np.loadtxt('logs/drive3.csv',delimiter=',')
    t=full[:,:9].copy()
 t[:,3:5]=old[:,1:3]
seed=Path('logs/r6_seed.txt').read_text()
m=np.load('logs/r6_mesh.npy')
phase=np.cumsum(np.loadtxt('logs/r6_rpm.csv',delimiter=',')*(2*np.pi/30000),axis=0)%(2*np.pi)
if drive:phase=np.cumsum(full[:,9:13]*(2*np.pi/30000),axis=0)%(2*np.pi)
g=gl.create_standalone_context()
f=g.simple_framebuffer((1440,1040),components=4)
f.use()
g.enable(gl.DEPTH_TEST)
p=g.program(vertex_shader="""#version 330
in vec3 v,n,c;in float prop;out vec3 color;uniform mat3 rot;uniform vec2 xy;uniform vec4 angles;
void main(){
 vec3 a=v,b=n;
 if(prop>.5){
 vec2 s=sign(v.xy);vec2 hub=47.*s;
 float f=angles[(s.x>0?1:0)+(s.y<0?2:0)]*s.x*s.y;
 mat2 R=mat2(cos(f),sin(f),-sin(f),cos(f));
 a.xy=hub+R*(v.xy-hub);b.xy=R*n.xy;}
 vec3 q=rot*(a-vec3(0,0,12));q.xy+=xy;
 gl_Position=vec4(q.x/135,q.y/97.5,-q.z/180,1);
 vec3 N=rot*b;
 float light=max(0.,dot(N,normalize(vec3(-.5,.4,.85))));
 color=c*(.49+.63*light)+.21*pow(max(0.,dot(N,normalize(vec3(-.3,.23,1)))),18);
}""",fragment_shader="""#version 330
in vec3 color;out vec4 frag;
void main(){frag=vec4(color,1);}""")
vao=g.vertex_array(p,[(g.buffer(m),'3f 3f 3f 1f','v','n','c','prop')])
white='#edf5fa';grey='#a2b8cc';mint='#4ae4cc';gold='#ffba62'
@lru_cache(None)
def font(sz,b):return ImageFont.truetype('msyhbd.ttc' if b else 'msyh.ttc',sz)
def txt(x,y,s,sz=20,col=white,b=False):d.text((x,y),s,font=font(sz,b),fill=col,anchor='lm')
base=Image.new('RGB',(1280,720),'#091523')
d=ImageDraw.Draw(base)
txt(34,42,'R7i   /   定点悬停仿真',31,white,True)
label='v2 对照' if compare else 'robust'
if drive:label='v3 / v2'
txt(395,46,f'R6 无护架    /    离线 {label}    /    工况 07    /    种子 {seed}',18,grey)
d.rounded_rectangle((24,88,744,608),14,'#cedce5')
for i in range(-8,9):
 x=344+i*53.333;y=332+i*38.36
 if 26<x<742:d.line((x,90,x,606),'#b9cdda' if i else '#8daabd',1)
 if 90<y<606:d.line((25,y,743,y),'#b9cdda' if i else '#8daabd',1)
txt(786,116,'水平轨迹',24,white,True)
txt(998,118,'v3 联合' if drive else ('新版' if compare else '机体'),19,mint,True);txt(1100,118,'v2 基线' if drive else ('原版' if compare else '飞控估计'),19,gold,True)
for i in range(-4,5):
 x=1110+i*50 if drive else 1074+i*51;y=336-i*(50 if drive else 51)
 if 795<x<1245:d.line((x,157,x,514),'#20374d' if i else '#658397')
 if 150<y<520:d.line((786,y,1244,y),'#20374d' if i else '#658397')
txt(788,542,'每格 20 mm     十字交点为起点' if drive else '每格 10 mm     十字交点为起点',17,grey)
txt(788,586,'距起点',18,grey)
txt(32,650,'最近 10 秒累计路程',20,white,True)
txt(32,686,'目标 ≤ 50 mm',18,grey)
start=(t[5000:,7]-t[:-5000,7]).argmax()
peak=start+5000
def frame(i):
 global d
 im=base.copy()
 _,x,y,u,v,r,h,a,o=t[i]
 view=Rotation.from_euler('zx',[158,-44],degrees=True)
 mat=(view*Rotation.from_euler('xy',[-h,r],degrees=True)).as_matrix()
 p['rot'].write(mat.T.astype('f').tobytes())
 p['angles'].value=tuple(phase[i])
 dx,dy,_=view.apply([x,-y,0])
 p['xy'].value=(-15+dx,6+dy)
 f.clear(0,0,0,0);vao.render()
 layer=Image.frombytes('RGBA',f.size,f.read(components=4)).transpose(Image.Transpose.FLIP_TOP_BOTTOM).resize((720,520),Image.Resampling.LANCZOS)
 im.paste(layer,(24,88),layer)
 d=ImageDraw.Draw(im)
 txt(42,111,'142.9 g   /   EVE 50PL   /   四电机模型' if drive else 'EVE 50PL    /    动力待标定',17,'#294159',True)
 txt(44,585,f'横滚 {r:+.2f}°     俯仰 {h:+.2f}°',17,'#294159',True)
 txt(460,585,f'模拟均速  {full[i,9:].mean():.0f} rpm' if drive else '桨叶按日志转速示意',17,'#294159')
 txt(1045,43,f'{i/500:05.2f}  /  15.00 s',23,white,True)
 d.line((28,77,28+1224*i/7500,77),mint,3)
 for j,c in [(3,gold),(1,mint)]:
    center,scale=(1110,2.5) if drive else (1074,5.1)
    pts=[(center+scale*xx,336-scale*yy) for xx,yy in t[:i+1:4,j:j+2]]
    X,Y=center+t[i,j]*scale,336-t[i,j+1]*scale
    d.line(pts+[(X,Y)],c,3)
    d.ellipse((X-6,Y-6,X+6,Y+6),c,white,2)
 txt(872,584,f'{np.hypot(x,y):.1f} mm',25,mint,True)
 txt(1050,584,f'{np.hypot(u,v):.1f} mm',25,gold,True)
 dist=a-t[max(0,i-5000),7]
 if compare:
    before=old[i,7]-old[max(0,i-5000),7]
    for y,val,color in [(646,dist,mint),(687,before,gold)]:
        txt(255,y,f'{val:.1f} mm',23,color,True)
        d.rounded_rectangle((458,y-6,459+val*(1.15 if drive else 1.7),y+6),5,color)
    at=516 if drive else 543
    d.line((at,626,at,705),white,2)
    txt(968,667,'未满 10 秒' if i<5000 else f'新版变化  {dist-before:+.1f} mm',21,white)
    return im
 txt(255,667,f'{dist:.1f} mm',29,gold if dist>50 else mint,True)
 d.rounded_rectangle((458,658,971,676),8,'#273d51')
 d.rounded_rectangle((458,658,459+dist*1.7,676),7,mint if dist<=50 else gold)
 d.line((543,645,543,689),white,3)
 txt(995,667,'未满 10 秒' if i<5000 else ('超过目标' if dist>50 else '达标'),20,grey if i<5000 else gold)
 return im
prefix='logs/compare' if compare else 'logs/r6'
if drive:prefix='logs/drive'
if __name__=='__main__':
 frame(peak).save(prefix+'.png')
 video=ff.write_frames(prefix+'.mp4',(1280,720),fps=25,codec='libx264',quality=8,output_params=['-movflags','+faststart'])
 video.send(None)
 for i in range(0,7501,20):video.send(frame(i).tobytes())
 video.close()
