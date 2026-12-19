from movie4 import *
from scipy.signal import butter,sosfilt
old=np.loadtxt('logs/review1.csv',delimiter=','); new=np.loadtxt('logs/closed.csv',delimiter=',')
blue='#86b9ff'; oldc='#ff8b6b'; newc='#47efd4'; light='#b5c9da'; white='#f5f7fa'
body=g.vertex_array(p,[(g.buffer(m[m[:,-1]==0]),'3f 3f 3f 1f','v','n','c','prop')])
disk=g.program(vertex_shader='''#version 330\nin vec2 point;in vec2 hub;uniform mat3 rot;uniform vec2 xy;out vec2 q;void main(){q=point;vec3 v=rot*vec3(point+hub,0.45);v.xy+=xy;gl_Position=vec4(v.x/135,v.y/97.5,-v.z/180,1);}''',fragment_shader='''#version 330\nin vec2 q;out vec4 color;void main(){float r=length(q);if(r>38.)discard;float alpha=clamp(4./max(1.,r),.10,1.);color=vec4(.23,.31,.36,alpha+(r>37.4?.18:0.));}''')
pv=np.array([[x,y,u,v] for u in (-47,47) for v in (-47,47) for x,y in [(-38,-38),(38,-38),(38,38),(38,38),(-38,38),(-38,-38)]],dtype='f'); rotors=g.vertex_array(disk,[(g.buffer(pv),'2f 2f','point','hub')]);g.enable(gl.BLEND);g.blend_func=gl.SRC_ALPHA,gl.ONE_MINUS_SRC_ALPHA
view=Rotation.from_euler('zx',[158,-44],degrees=True)
base=Image.new('RGB',(1280,768),'#091523'); d=ImageDraw.Draw(base)
def tx(x,y,s,n=18,c=white,b=False,anchor='lm'): d.text((x,y),s,font=font(n,b),fill=c,anchor=anchor)
tx(28,42,'R7i / 真闭环审核',30,white,True);tx(420,44,'142.9 g · 同一扰动 · 同一时间轴',18,light)
tx(786,118,'机体真值 vs 飞控估计',23,white,True);tx(930,120,'旧版失效基线',17,oldc,True);tx(1080,120,'新版一致光流',17,newc,True);tx(1180,120,'估计',17,blue,True)
cx,cy=1050,312
for k in range(-6,7):
 x=cx+k*50;y=cy+k*50
 if 780<x<1248:d.line((x,151,x,470),'#48718c' if not k else '#203950')
 if 151<y<470:d.line((780,y,1248,y),'#48718c' if not k else '#203950')
d.ellipse((cx-37.5,cy-37.5,cx+37.5,cy+37.5),outline=white,width=2);tx(788,490,'白圈半径 5 mm / 绿色=机体真值 / 蓝色=估计',16,light)
for y,label in [(539,'末端距起点'),(589,'最大偏移'),(640,'最差10秒路程')]:tx(786,y,label,18,light)
tx(787,709,'验收线  最大偏移 < 5 mm  ·  10 秒路程 ≤ 50 mm',18,white)
tx(30,563,'新版传感器链路（原始 / 滤波）',19,white,True);tx(558,563,'光流与 IMU 同步',17,light);d.line((30,664,744,664),'#3a566c')
# sensor strip from new: flow raw/filtered
for ch,c in [(25,oldc),(27,newc)]: d.line([(30+714*i/7500,664-1.25*new[i,ch]*1000) for i in range(7501)],c,1)
tx(30,741,'0 s',15,light);tx(703,741,'15 s',15,light)
oldpeak=np.maximum.accumulate(np.linalg.norm(old[:,1:3],axis=1));newpeak=np.maximum.accumulate(np.linalg.norm(new[:,1:3],axis=1));oldpath=np.maximum.accumulate(old[5000:,7]-old[:-5000,7]);newpath=np.maximum.accumulate(new[5000:,7]-new[:-5000,7])
def frame(i):
 global d
 out=base.copy(); a=new[i];mat=(view*Rotation.from_euler('xy',[-a[6],a[5]],degrees=True)).as_matrix();dx,dy,_=view.apply([a[1],-a[2],0])
 for sh in (p,disk):sh['rot'].write(mat.T.astype('f').tobytes());sh['xy'].value=(-10+dx,dy)
 f.clear(.805,.86,.90,1);body.render();rotors.render(); b=Image.frombytes('RGB',f.size,f.read(components=3)).transpose(Image.Transpose.FLIP_TOP_BOTTOM).resize((720,520),Image.Resampling.LANCZOS);out.paste(b.crop((0,45,720,496)),(24,84));d=ImageDraw.Draw(out)
 tx(41,109,'新版机体 / 固定镜头',17,'#294159',True);tx(42,511,f'横滚 {a[5]:+.2f}°  俯仰 {a[6]:+.2f}°',17,'#294159');tx(1046,43,f'{i/500:05.2f} / 15.00 s',23,white,True);d.line((29,75,29+1221*i/7500,75),newc,3);d.line((30+714*i/7500,585,30+714*i/7500,731),white,2)
 for dat,c,est in [(old,oldc,False),(new,newc,False),(new,blue,True)]:
  xy=dat[:i+1:5,3:5] if est else dat[:i+1:5,1:3];pts=[(cx+x*7.5,cy-y*7.5) for x,y in xy];d.line(pts,c,3);x,y=pts[-1];d.ellipse((x-5,y-5,x+5,y+5),c,white)
 tx(925,539,f'{np.hypot(*old[i,1:3]):.1f} mm',20,oldc,True);tx(1070,539,f'{np.hypot(*new[i,1:3]):.1f} mm',20,newc,True);tx(1195,539,f'{np.hypot(*new[i,3:5]):.1f} mm',20,blue,True)
 tx(925,589,f'{oldpeak[i]:.1f} mm',20,oldc,True);tx(1070,589,f'{newpeak[i]:.1f} mm',20,newc,True);tx(925,640,f'{oldpath[i-5000]:.1f} mm' if i>=5000 else '—',20,oldc,True);tx(1070,640,f'{newpath[i-5000]:.1f} mm' if i>=5000 else '—',20,newc,True)
 return out
if __name__=='__main__':
 frame(7500).save('logs/closed_compare.png');vid=ff.write_frames('logs/closed_compare.mp4',(1280,768),fps=50,codec='libx264',quality=8,output_params=['-movflags','+faststart']);vid.send(None)
 for i in range(0,7501,10):vid.send(frame(i).tobytes())
 vid.close()
