"""Host tests of the sketch's horizontal loop and mixer. No board or network."""
from pathlib import Path
import subprocess,tempfile
root=Path(__file__).resolve().parents[2]
sketch=root/'firmware/r7i_flight_cam'
s=(sketch/'r7i_flight_cam.ino').read_text()
def block(begin,end):
    a=s.index(begin)
    return s[a:s.index(end,a)]
code=r'''
#include <cstdio>
#include <cassert>
#include <random>
#include "navigation12.h"
#include "contact10.h"
#include "flow169.h"
#define constrain(x,a,b) fminf(b,fmaxf(a,x))
struct {int mthr=980;} P;
static uint32_t now=0;
uint32_t millis(){return now;}
struct {uint32_t us,seq,ms;int16_t x,y,q;bool seen;} sample{};
const float PI_F=3.14159265f;
''' +block('static inline float smooth01','\n')+'\n'+block('static bool g_altHold','static bool softLanding')+block('static inline float lpfStep','// ----')+block('struct HVelKF','static void controlStep')+block('static void resetFlowHistory','static void disarm')+block('static void mixOutput','// ----')+block('struct Pid {','\n};')+r'''
};
bool hasFlow=true;
uint8_t flowQuality=0;
uint32_t flowSampleMs=0;
''' + block('static volatile float flowEvidence','static volatile uint32_t flowSeq') + r'''
void readiness(){
  now=1000;
  for(int q:{8,24,25}){
    flowQuality=q;
    for(int i=0;i<100;i++){now+=20;observeFlow(now,q);}
    assert(flowVerified()==(q>=25));
  }
  now+=41;
  assert(!flowVerified());
  for(int i=0;i<100;i++){now+=50;observeFlow(now,120);}
  assert(!flowVerified());
}
void tick(float g_gr=0,float g_gp=0,float cyaw=1,float syaw=0,float rollF=0){
  float dt=.002f,pitchF=0;
  int thr=640;
  float acc=9.81f*sinf(rollF*PI_F/180);
  hKfPredict(acc*cyaw,acc*syaw,dt);
  hVelX=hKf.v[0];hVelY=hKf.v[1];
''' + block('  const uint32_t age169=','  DIAG_STAGE(5);') + r'''
  assert(isfinite(flowTrimR+flowTrimP+posEstX+posEstY));
}
'''
tests=r'''
void clockTest(){
  FlowFrame12 f;
  uint32_t seq=0xfffffffeu,t=0xfffff000u;
  auto push=[&](int usec,int q=120,int skip=1){
    seq+=skip;t+=usec;
    return f.step(seq,t,true,0,q,1,-1,0,0,usec*.000001f,.5f);
  };
  assert(push(20000)==f.Rejected);
  assert(push(8000)==f.Accepted);
  assert(push(40000)==f.Accepted && seq==1);
  assert(push(7999)==f.Rejected && !f.valid && f.x.output==0);
  assert(push(40001)==f.Rejected);
  assert(push(20000,24)==f.Rejected);
  assert(push(20000,25)==f.Accepted);
  assert(push(20000,120,2)==f.Rejected && f.y.filter.pending==0);
  assert(push(20000)==f.Accepted);
  assert(!f.distanceStep(true,true,1,41,.002f));
  assert(!f.distanceStep(true,false,1,0,.002f));
  assert(!f.distanceStep(false,true,1,0,.002f));
  assert(f.step(++seq,t+20000,true,0,120,0,0,1,1,.010f,.5f)==f.Rejected);
  for(float dt:{.008f,.012f,.02f,.032f,.04f}){
    FlowAxis12 x;
    float rate=20,scale=.242f;
    x.update(-rate*scale*dt/.02f,rate,scale,.5f,dt);
    assert(fabsf(x.input)<1e-6f);
    for(float h:{.12f,.5f,1.f,2.2f}){
      for(float speed:{-.72f,.72f}){
        FlowAxis12 v;
        for(int i=0;i<5;i++)v.update(speed*900*dt/h-rate*scale*dt/.02f,rate,scale,h,dt);
        assert(fabsf(v.input-speed)<1.e-5f);
      }
    }
  }
  FlowAxis12 spike;
  spike.update(46,0,.242f,.5f,.02f);
  assert(spike.input<=1.f/3 && spike.input>0);
  spike.update(0,0,.242f,.5f,.02f);
  assert(spike.input==0);
}
void transport(int sign,int q,bool rotated){
  resetNavigation();
  altFiltMm=500;
  float old=0;
  for(int i=0;i<2500;i++){
    if(i==2000)posEstX=posEstY=0;
    if(i%10==0)sample={now*1000,1+sample.seq,now,(int16_t)sign,0,(int16_t)q,true};
    tick(0,0,!rotated,rotated);
    if(i>=2000)old+=(rotated?hVelY:hVelX)*.002f*posConf;
    now+=2;
  }
  float measured=rotated?posEstY:posEstX;
  printf("q=%d yaw=%d ideal=%+.3f weighted=%+.3f rc12=%+.3f mm\n",q,90*rotated,sign*500.f/18,1000*old,1000*measured);
  assert(fabsf(measured-sign*.5f/18)<.0002f);
  assert(fabsf(rotated?posEstX:posEstY)<1.e-6f);
  // X on the sensor must request opposite body roll at both headings.
  assert(flowTrimR*sign<0 && fabsf(flowTrimP)<1.e-6f);
  float lastX=posEstX,lastY=posEstY;
  sample.q=0;sample.seq++;sample.ms=now;sample.us=now*1000;
  tick();
  assert(!motion.valid && !g_posActive && !flowAx && !flowAy && !flowVxF);
  assert(posEstX==lastX && posEstY==lastY);
  for(int i=0;i<10;i++){now+=2;tick();}
  sample.q=q;sample.seq++;sample.ms=now;sample.us=now*1000;
  tick();
  assert(motion.valid && !flowAx && !flowAy);
  for(int i=0;i<60;i++){now+=2;tick();}
  assert(!motion.valid && !posConf && !flowAx && !flowAy);
  resetNavigation();
  assert(!motion.started && !hKf.ready && !posEstX && !posEstY && !flowTrimR && !flowTrimP);
}
void exposureTest(){
  resetNavigation();altFiltMm=500;
  float measured=0;
  for(int k=0;k<900;k++){
    now+=2;
    if(k%10==0)sample={now*1000,sample.seq+1,now,12,0,130,true};
    tick(0,0,1,0,1.35f);
    if(k%10==0 && motion.valid)measured+=motion.x.output*.020f;
    assert(fabsf(posEstX-leadX-measured)<.00001f);
    assert(fabsf(leadX)<=.0521f);
  }
  assert(leadX>.002f);
  now+=2;
  sample={now*1000,sample.seq+1,now,0,0,0,true};
  tick();
  assert(leadX==0 && leadY==0 && fabsf(posEstX-measured)<.00001f);
  for(int i=0;i<200;i++){now+=2;tick();}
  assert(!station.weight && fabsf(posEstX-measured)<.00001f);
  resetNavigation();
}
void braking(){
  exposureTest();
  for(int sign:{-1,1}){
    Release12 b;
    float x=0,y=0,ax=0,ay=0;
    for(int i=0;i<1000;i++){
      b.step(.1f*sign,0,.1f*sign,0,.002f,1,x,y,ax,ay);
      assert(!ax && !ay && !x && !y);
    }
    for(int i=0;i<500;i++){
      b.step(0,0,.1f*sign,0,.002f,1,x,y,ax,ay);
      assert(ax*sign<=0 && fabsf(ax)<=.12f && !ay && !y);
    }
    assert(x*sign>.028f && x*sign<=.0311f);
    b.x=.1f*sign;
    b.step(0,0,-.1f*sign,0,.002f,1,x,y,ax,ay);
    assert(!ax && !ay);
    b.step(0,0,.1f*sign,0,.002f,0,x,y,ax,ay);
    assert(!ax && !ay && !b.x && !b.y);
  }
}
void outputs(){
  Pid pid;
  pid.reset(0);pid.kp=.4f;pid.ki=.22f;pid.kd=.0125f;
  assert(pid.step(0,5,.002f,150,30)<0);
  int o[4];
  mixOutput(640,8,0,0,o);
  assert(o[0]==648 && o[1]==632 && o[2]==648 && o[3]==632);
  mixOutput(640,0,8,0,o);
  assert(o[0]==648 && o[1]==648 && o[2]==632 && o[3]==632);
  std::mt19937 rng(1115);
  for(int i=0;i<50000;i++){
    int t=rng()%981;
    auto demand=[&](){return int(rng()%1801)-900;};
    float x=demand(),y=demand(),z=demand();
    mixOutput(t,x,y,z,o);
    for(int k:o)assert(k>=0 && k<=P.mthr && (t>0 || !k));
  }
  mixOutput(640,NAN,0,0,o);
  for(int k:o)assert(!k);
}
int main(){
  readiness();clockTest();braking();outputs();
  transport(1,120,false);transport(-1,60,false);
  transport(1,25,true);transport(-1,120,true);
}'''
if __name__=='__main__':
    with tempfile.TemporaryDirectory() as d:
        exe=Path(d)/'nav'
        subprocess.run(['g++','-std=c++17','-O2','-I',str(sketch),'-x','c++','-','-o',str(exe)],input=code+tests,text=True,check=True)
        subprocess.run([exe],check=True)
