"""Run with Linux Python 3 and g++ from r6/. No board or network access."""
from pathlib import Path
import json,subprocess,csv,statistics as st,tempfile,sys,os
from concurrent.futures import ThreadPoolExecutor
fit=json.loads(Path('logs/drive.json').read_text())
vec=lambda k:','.join(map(str,fit[k]))
header=f"""constexpr double hoverRPM={fit['hover_rpm']},lagSec={fit['tau_ms']/1000};
constexpr double gainRPM[4]={{{vec('rpm_per_unit')}}},offRPM[4]={{{vec('offset_rpm')}}};
"""
s=Path('hover.cpp').read_text()
def patch(old,new):
    global s
    assert s.count(old)==1,old
    s=s.replace(old,new)
patch('void run(float tau', '''#include "drive.hpp"
#include "flow3.hpp"
int version,delaySteps;
double massG,side,motorScale,lead,lim;
void run(float tau''')
patch('struct Observer {','struct Observer {\n  bool timed=false;')
patch('double innovation=w*cap5*std::tanh(((dz-integral)/seconds-e)/cap5);','''double innovation=w*cap5*std::tanh(((dz-integral)/seconds-e)/cap5);
        if(timed){
          // A fixed count variance becomes speed variance proportional to h^2/dt^2.
          double ratio=(seconds/.020)*(.50/height);
          double precision=ratio*ratio;
          double adjust=std::clamp(precision/(1+K[0]*(precision-1)),.45,1.55);
          innovation=w*adjust*cap5*std::tanh(((dz-integral)/seconds-e)/cap5);
        }''')
patch('offline4::Observer east,north;', 'offline4::Observer east,north; east.timed=north.timed=(version&16);')
patch(' Axis X,Y;', ''' Axis X,Y;
 RotorPlant body(massG,side,motorScale,delaySteps);
 if(version&8)body.driveLead=lead;
 Optical3 flowR,flowP;
 double err=0,peak=0,maxTilt=0;
''')
patch('   fusion.update(','''   if(version&1){
     flowX=flowR.correct(g_gr,rollF,fresh,flowX,.001*altFiltMm,flowQuality,.79);
     flowY=flowP.correct(g_gp,pitchF,fresh,flowY,.001*altFiltMm,flowQuality,.57);
   }else fusion.update(''')
patch('   ox=posEstX;', '''   err+=pow(X.x-posEstX,2)+pow(Y.x-posEstY,2);
   peak=max(peak,hypot(X.x,Y.x));
   maxTilt=max(maxTilt,max(abs(X.a),abs(Y.a)));
   ox=posEstX;''')
s=s[:s.index('   if(tau==.20f')] + r'''   if(getenv("TRACE3") && tau==.20f && bias==0 && noisy){
     static FILE* f=fopen(getenv("TRACE3"),"w");
     fprintf(f,"%d,%.9f,%.9f,%.9f,%.9f,%.9f,%.9f,%.9f,%.9f,%.3f,%.3f,%.3f,%.3f\n",2*i,X.x*1000,Y.x*1000,posEstX*1000,posEstY*1000,rollF,pitchF,arc.back(),odom.back(),body.rpm[0],body.rpm[1],body.rpm[2],body.rpm[3]);
   }
   metrics.tick(i,posEstX,posEstY,X.g,Y.g,X.x,Y.x);
   Error w3=disturb(i);
   if(version&32)w3.ax=w3.ay=0;
   if(version&64)w3.rx=w3.ry=0;
   body.step(X,Y,flowTrimR,flowTrimP,bias,tau,w3);
''' + s[s.index('#else\n   X.move'):]
patch(' metrics.report(base,tau,bias,noisy,dropout,drift,worst,est);',''' cout<<worst<<" "<<est<<" "<<1000*sqrt(err/7501)<<" "<<peak*1000<<" "<<maxTilt<<" "<<body.clips<<" "<<sqrt(metrics.gx/metrics.n)<<" "<<sqrt(metrics.gy/metrics.n)<<"\\n";''')
patch('if(five)replaceFrames();','''if(five)replaceFrames();
   cin>>version>>massG>>side>>motorScale>>delaySteps>>lead>>lim;
   if(version&8)model.rateCancel*=lim;''')
tmp=tempfile.TemporaryDirectory()
patch('flowX=X.read(noisy?', 'flowX=X.read(noisy && !(version&128)?')
patch('flowY=Y.read(noisy?', 'flowY=Y.read(noisy && !(version&128)?')
if os.environ.get('R6_FUSION4')=='1':
    from inject4 import extend
    extend(patch)
    if os.environ.get('R6_SENSOR11')=='1':
        from sensor_run import extend11
        extend11(patch)
        if os.environ.get('R6_A')=='1':
            from vertical_a import couple
            couple(patch)
        if os.environ.get('R6_ORIGIN5')=='1':
            from origin5 import origin_patch
            origin_patch(patch)
Path(tmp.name,'drive_fit.hpp').write_text(header)
exe=tmp.name+'/sim'
subprocess.run(['g++','-std=c++17','-DCALIBRATE','-O3','-I.', '-I'+tmp.name,'-x','c++','-','-o',exe],input=s,text=True,check=True)
pool=ThreadPoolExecutor(6)
base=Path('logs/v2-jobs.txt').read_text().split()
nom=(142.9,.094,1,fit['delay_ms']//2)
def run(args):
    seed,m,v,config,trace=args
    row=[seed,*base[1:-1],m,v[0],*config,*v[1:]]
    env=dict(os.environ)
    env.pop('TRACE3',None)
    if trace:env['TRACE3']=trace
    data=subprocess.check_output([exe],input=' '.join(map(str,row))+'\n',text=True,env=env)
    a=[list(map(float,l.split())) for l in data.splitlines()]
    assert len(a)==18
    return a
def study(variants,ids,configs,out=None):
    tasks=[(k,m,v,c,None) for v in variants for c in configs for k in ids for m in (0,1)]
    data=list(pool.map(run,tasks))
    if out:
        with open('logs/'+out+'.csv','w',newline='') as f:
            w=csv.writer(f)
            w.writerow('variant,grams,side_m,motor_scale,delay_steps,seed,model,case,path_mm,est_mm,error_mm,peak_mm,tilt_deg,clips,roll_rms,pitch_rms'.split(','))
            for (k,m,v,c,_),a in zip(tasks,data):
                for i,r in enumerate(a):w.writerow([variants.index(v),*c,k,m,i+1,*r])
    for v in variants:
        for m in (0,1):
            a=[r for t,b in zip(tasks,data) if t[2]==v and t[1]==m for r in b]
            print(v,m,[(round(st.median(z),1),round(max(z),1)) for z in zip(*a)][:7],flush=True)
if __name__=='__main__':
    if '--diagnose' in sys.argv:
        study([(25+32*i,.05,.45) for i in range(8)],range(7200,7224),[nom],'drive_diagnosis')
        sys.exit()
    vs=[(0,0,1),(17,0,1),(8,.05,.45),(25,.05,.45)]
    for i in (0,3):
        run((1115,1,vs[i],nom,'logs/drive'+str(i)+'.csv'))
    study(vs,range(6000,6096),[nom],'drive_pair')
    study([vs[0],vs[3]],range(7100,7112),
          [(142.9,.07,1,7),(142.9,.12,1,7),(142.9,.094,.7,3),(142.9,.094,1.3,10),
           (137.9,.094,1,7),(147.9,.094,1,7)],'drive_stress')
