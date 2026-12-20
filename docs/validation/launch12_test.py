"""Exercise the actual vertical estimator and throttle branches without a board."""
import csv
from itertools import product
import subprocess
import tempfile
from pathlib import Path
from nav12_test import block, sketch

source = r'''
#include <cassert>
#include <cstdio>
#include <algorithm>
#include "navigation12.h"
#include "contact10.h"
#define constrain(x,a,b) std::clamp((x),(a),(b))
''' + block('static bool g_altHold','static uint32_t tiltMs') + block('struct AltKF {','#define DIAG_STAGE') + r'''
struct {int idle=0,mthr=980;} P;
constexpr float R2D=57.2957795f,dt=.002f;
constexpr int M_FLY=1,CTRL_HZ=500,F_LAUNCH=128,F_LINK=2,F_BATT=8;
uint32_t nowMs=0,baroSeq=0;
bool g_armed=true,hasRanger=true,hasBaro=true,lowBat=false,autoLowLand=false,still=true;
int g_mode=M_FLY,g_thr=0,vbatMv=3850,lowCap=0,g_vcomp=1,fault=0,linkAge=0,g_fault=0;
float g_az=1.f,g_yaw=0,rollF=0,pitchF=0,baroAltMm=0,thrAvg=0,linkConf=1,slewThr=0;
float hVelX=0,hVelY=0;
float g_stkRoll=0,g_stkPitch=0,g_stkYaw=0;
uint32_t lastSeq=1;
bool flowVerified(){return true;}
struct {float v[2]={};} hKf;
void hKfPredict(float,float,float){}
void hKfReset(){}
void disarm(int f){g_armed=false;fault=f;g_thrOutPrev=0;}
bool gyroReady(uint32_t){return still;}
uint32_t millis(){return nowMs;}
Range12 frame;
Range12 readRange(){return frame;}
GroundWindow12 window;
void sample(int mm,int status=0){
  frame={mm,(uint8_t)status,nowMs,frame.seq+1u,window.push(mm,status,nowMs)};
}
void tick(){
''' + block('  const int cmdRaw = g_thr;', '  DIAG_STAGE(4);') + r'''
}
int main(int argc,char**argv){
  int scenario=atoi(argv[1]);
  if(scenario==0){
    for(int mm=1;mm<15;mm++){
      window={};nowMs=0xffffffb0u;
      for(int i=0;i<5;i++,nowMs+=40){
        sample(mm);assert(frame.groundReady(nowMs)==(i==4));
        assert(frame.value(nowMs)==-1);
      }
      assert(!frame.groundReady(frame.at+101));
      sample(mm,4);assert(!frame.groundReady(nowMs));
      for(int i=0;i<4;i++){nowMs+=40;sample(mm);assert(!frame.groundReady(nowMs));}
      nowMs+=100;sample(mm);assert(!frame.groundReady(nowMs));
    }
    for(int i=0;i<30;i++){nowMs+=40;sample(i%2?5:14);assert(!frame.groundReady(nowMs));}
    for(int i=0;i<30;i++){sample(10);assert(!frame.groundReady(nowMs));}
    puts("PASS near window, stale, error, spread, duplicate time and wrap");return 0;
  }
  if(scenario<=2){
    int mm,baro,cmd;unsigned id;
    int takeover=-1,t0=-1;
    while(scanf("%u%d%u%f%d%d%d%f%f",&nowMs,&mm,&id,&g_az,&baro,&cmd,&vbatMv,&rollF,&pitchF)==9){
      if(cmd && t0<0)t0=nowMs;
      if(frame.seq!=id){
        if(scenario==2 && (t0<0 || nowMs-t0<540))mm=9+int(id%4);
        sample(mm);frame.seq=id;
      }
      if(baroAltMm!=baro)++baroSeq;
      baroAltMm=baro;g_thr=cmd;tick();
      assert(g_armed && !launch12.aborting);
      if(cmd){
        assert(g_altActive && altKfReady && launch12.relative==(scenario==2));
        if(!launch12.bridging && takeover<0)takeover=nowMs-t0;
      }
    }
    assert(scenario==1?takeover==0:takeover>540 && takeover<900);
    printf("replay variant=%d takeover_ms=%d\n",scenario,takeover);return 0;
  }
  const float hover=atof(argv[2]),bias=atof(argv[3]),delay=atof(argv[4]);
  float z=0,v=0,motor=0,a=0,peak=0;
  float pastZ[64]={};
  int history[64]={},takeover=-1,last=0,abortAt=-1;
  const int lag=argc>5 ? atoi(argv[5])/2 : 10;
  g_posActive=true;
  for(int i=-150;i<(scenario>=14?6500:2000) && g_armed;i++){
    nowMs=1000+2*i;
    const float seen=pastZ[(i+256-lag)%64];
    pastZ[(i+256)%64]=z;
    if(i%20==0 && !(scenario==5 && i>=0) && !(scenario==8 && i>=-60)){
      sample(i<0 || seen<30 || scenario==4 ? 9+int(frame.seq%4) :
             scenario==9 ? 60 : int(seen+10),scenario==6 && i>=20?1:0);
      baroAltMm=z+.536f*last*last/1000.f;++baroSeq;
    }
    g_thr=i<0?0:533;
    if(scenario>=14 && i>=1400)linkAge=(i-1400)*2;
    if(scenario==14 && i>=4050)linkAge=0; // late climb after landing latch
    if(scenario==15 && i>=2192){linkAge=(i-2192)%28*2;lastSeq=2+(i-2192)/28;}
    if(scenario==7 && i==265)g_thr=0;
    if(scenario==10 && i>=260)g_thr=380;
    if(scenario==11 && i>=0)still=false;
    if(scenario==12 && i>=260)autoLowLand=true;
    if(scenario==13 && i>=240 && i<250)g_thr=380;
    g_az=1.f+a/9810.f+bias;
    tick();
    if(i<0){assert(!g_thrOutPrev);continue;}
    if(scenario==7 && i==265){assert(!g_thrOutPrev);return 0;}
    if(launch12.aborting){
      if(abortAt<0)abortAt=i*2;
      assert(g_thrOutPrev<=last);
    }else if(g_armed && !pilotLink.landing){
      assert(g_altActive && altKfReady);
      if(!launch12.bridging && takeover<0)takeover=2*i;
      if(i>0 && i<600)assert(g_thrOutPrev<=last+2);
    }
    if(scenario==8 || scenario==11)assert(!g_thrOutPrev);
    if(scenario==14 && i>=3900 && g_armed)assert(pilotLink.landing);
    if(scenario>=14 && z>100)assert(g_armed && g_thrOutPrev>=400);
    if(scenario>=14 && i>=1550 && i<3900){
      assert(g_armed && !pilotLink.landing && z>420 && z<560);
      assert(pilotLink.holding==(scenario==14 || i<2248));
    }
    last=g_thrOutPrev;
    if(scenario>=14 && i>=1400 && i%10==0)
      fprintf(stderr,"%d,%d,%.2f,%.2f,%d,%d\n",scenario,(i-1400)*2,z,altFiltMm,last,(int)linkStage);
    history[i%64]=last;
    motor+=(history[(i+64-int(delay/2))%64]-motor)*(dt/.050f);
    a=9810.f*(motor*motor/(hover*hover)-1.f)-.4f*v;
    if(z<=0 && a<0)a=0;
    v+=a*dt;z+=v*dt;if(z<0){z=0;v=0;}
    peak=fmaxf(peak,z);
  }
  printf("%d %.0f %.3f %.0f %d %d %.1f %.1f\n",scenario,hover,bias,delay,takeover,abortAt,peak,z);
  fflush(stdout);
  if(scenario==14)assert(!g_armed && takeover>0 && z<45 && fault==F_LINK);
  else if(scenario==3 || scenario==15)assert(g_armed && takeover>0 && takeover<1200 && fabsf(z-500)<70);
  else assert(!g_armed && fault==(scenario==12?F_BATT:F_LAUNCH) && takeover<0);
}
'''

with tempfile.TemporaryDirectory() as d:
    exe=Path(d)/'launch'
    subprocess.run(['g++','-std=c++17','-O2','-I',str(sketch),'-x','c++','-','-o',str(exe)],
                   input=source,text=True,check=True)
    subprocess.run([exe,'0'],check=True)
    with Path(__file__).with_name('rc10-test3-20261220.csv').open() as f:
        next(f)
        rows=list(csv.DictReader(f))
    for flight in ['1','2']:
        data=[r for r in rows if r['flight']==flight]
        start=next(int(r['ms']) for r in data if int(r['cmd'])>=420)
        fields='ms rangeMm rangeSeq az baroMm cmd vb roll pitch'.split()
        replay=''.join(' '.join(r[k] for k in fields)+'\n' for r in data if int(r['ms'])-start<1600)
        for variant in ('1','2'):
            subprocess.run([exe,variant],input=replay,text=True,check=True)
    results=[]
    for args in product((550,587,600,640,680),(-.02,0,.02),(10,14,24),(20,40)):
        run=subprocess.run([exe,'3',*map(str,args)],text=True,stdout=subprocess.PIPE)
        if run.returncode: raise RuntimeError((args,run.stdout))
        results.append(list(map(float,run.stdout.split())))
    print('PASS',len(results),'vertical plant runs. takeover, peak, final ranges',
          [(min(x),max(x)) for x in (list(zip(*results))[i] for i in (4,6,7))])
    for case in range(4,14):
        subprocess.run([exe,str(case),'640','0','14'],check=True)
    for hover in ('550','587','680'):
        subprocess.run([exe,'4',hover,'0','14'],check=True)
    trace='case,ms,true_mm,estimate_mm,throttle,stage\n'
    for hover in ('550','587','640','680'):
        for variant in ('14','15'):
            p=subprocess.run([exe,variant,hover,'0','14'],check=True,text=True,stderr=subprocess.PIPE)
            if hover=='587':trace+=p.stderr
    Path(__file__).with_name('nav5-hold.csv').write_bytes(trace.encode())
    print('PASS stuck, missing, invalid, stop, stale before throttle, constant high, land, motion, low battery, delayed command')
