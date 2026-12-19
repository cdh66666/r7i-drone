extern double blend5,cap5;
#include <cmath>
#include <algorithm>
// Compare both angular contributions by their frame-to-frame innovation.
// No access to simulated pose, sensor variant, disturbance, or seed.
struct Rotation5 {
  double history[10]={},last[2]={},oldA=0;
  int cursor=0;
  void push(double v){
    history[cursor]=v;
    cursor=(cursor+1)%10;
  }
  double mean()const{
    double sum=0;
    for(int i=0;i<10;i++) sum+=history[(cursor+i)%10]*(i==0||i==9?1.:2.);
    return sum/18;
  }
  double evidence(double raw,double a,double b,double h,double seconds,double acc){
    double score=0;
    for(int m=0;m<2;m++){
      double v=(raw+(m?b:a))*h/(900*seconds);
      double e=(v-last[m]-.5*(oldA+acc)*seconds)/.04;
      score+=(m?-1:1)*std::min(6.,e*e);
      last[m]=v;
    }
    oldA=acc;
    return score;
  }
};
struct Flow5 {
  Rotation5 x,y;
  double time=0,odds=0;
  bool valid=false;
  void update(double gx,double gy,double ax,double ay,double dt,bool fresh,
              double h,double quality,float &dx,float &dy,double speed,double memory){
    x.push(gx);y.push(gy);time+=dt;
    if(!fresh)return;
    const double k=.15+.046/h;
    double a=k*gx,b=k*x.mean()*.79,c=k*gy,d=k*y.mean()*.57;
    if(time>=.008 && time<=.04 && quality>=25 && h>.12){
      double ex=x.evidence(dx,a,b,h,time,ax);
      double ey=y.evidence(dy,c,d,h,time,ay);
      if(valid)odds=std::clamp(memory*odds+speed*(ex+ey),-12.,12.);
      valid=true;
      double w=blend5/(1+std::exp(-odds));
      dx+=w*(b-a);dy+=w*(d-c);
    }else valid=false;
    time=0;
  }
};

double blend5,cap5;
double speed5,memory5;
extern double K[6],F[6];
#include <cmath>
#include <algorithm>
namespace offline4 {
// SI translation, degrees for angular channels. No access to plant or random generator.
struct Model {
  double alpha,beta,pole,lag,rateCancel,forceLead;
  double kp,kv,ka,kg;
  double adaptive=0,rateFilter=.012,rateLead=0;
};
inline double clip(double x,double b){return std::clamp(x,-b,b);}
struct Observer {
  double trimBias=0,d=0,j=0,e=0,q=0; double position=0,velocity=0,force=0,integral=0,seconds=0;
  double oldRate=0,oldTilt=0,previous=0,ripple=0,slow=0,lastForce=0,slope=0;
  bool primed=false,seen=false;
  double accBias=0,filtered=0;
  double gram=20,cross=0,oldU=0,oldY=0,dRate=0;
  double tick(const Model& m,double dt,double tilt,double gyro,bool fresh,double count,double height,double quality,double specific=NAN){
    constexpr double k=9.81*3.141592653589793/180., inner=.065;
    double tau=m.lag;
    if(primed){
      // Invert the nominal angular-rate dynamics. Remove quasi-static trim.
      double y=inner*(gyro-oldRate)/dt+oldRate, u=previous-oldTilt;
      // Regress first differences so slow torque disturbances cancel.
      // Regularize to the nominal model during unexcited hover.
      double du=u-oldU;
      gram=.998*gram+du*du;
      cross=.998*cross+du*(y-oldY-du/m.lag);
      oldU=u;oldY=y;
      tau=1/std::clamp(1/m.lag+m.adaptive*cross/(gram+20),1/.26,1/.14);
      double residual=y-u/tau;
      double dr=dt/(m.rateFilter+dt)*(clip(residual,90)-ripple);
      ripple+=dr;
      dRate+=dt/(.012+dt)*(dr/dt-dRate);
      slow+=dt/(.15+dt)*(ripple-slow);
      if(std::isfinite(specific)){
        filtered+=dt/(.022+dt)*(specific+accBias-filtered);
        force=filtered+.25*velocity;
        slope+=dt/(.07+dt)*((force-lastForce)/dt-slope);
        lastForce=force;
      }
      double dj=-F[0]*d-F[1]*j;
      d+=j*dt;
      j+=dj*dt;
      force=clip(trimBias+d,1.2);
      slope=j;
      if(seconds>.04)e=q=0;
      double dv=(k*tilt+(std::isfinite(specific)?specific+accBias:force-.25*velocity))*dt;
      integral+=(velocity+.5*dv)*dt;
      velocity+=dv;
      seconds+=dt;
    }
    primed=true;oldTilt=tilt;oldRate=gyro;
    if(fresh){
      // Optical flow integrates displacement over a frame. Compare with the
      // time integral of the predictor, not the instantaneous endpoint.
      if(seen && seconds>=.008 && seconds<=.04 && height>.12 && quality>=25){
        double dz=(count+(.15+.046/height)*gyro)*height/900.;
        double w=std::clamp((quality-25.)/60.,0.,1.);
        double u=F[2]*e+F[3]*q;
        q=F[4]*e+F[5]*q;
        e=u;
        double innovation=w*cap5*std::tanh(((dz-integral)/seconds-e)/cap5);
        velocity+=K[0]*innovation;
        trimBias=clip(trimBias+K[1]*innovation,.65);
        d+=K[2]*innovation;
        j+=K[3]*innovation;
        e+=K[4]*innovation;
        q+=K[5]*innovation;
      }
      seen=true;seconds=integral=0;
    }
    position+=dt*velocity;
    // State feedback from discretized attitude and angular-rate lag; feed
    // forward the equilibrium tilt for the observed external acceleration.
    double trim=-clip(force+m.forceLead*slope,.85)/k;
    double feedback=-m.kp*position-m.kv*velocity-(1+m.ka)*(tilt-trim)-m.kg*gyro;
    double cmd=tilt+(tau/m.lag)*feedback-m.rateCancel*tau*(ripple-slow+m.rateLead*dRate);
    double authority=seen?std::clamp((.18-seconds)/.1,0.,1.):0;
    previous=clip(cmd*authority,11);
    return previous;
  }
};
}

offline4::Model model; double K[6],F[6];
#include <cstdio>
#include <cmath>
#include <cassert>
#include <algorithm>
#include <fstream>
#include <vector>
#include "flow169.h"
#include "hold.h"
using namespace std;
#define constrain(x,a,b) fminf(b,fmaxf(a,x))
constexpr float PI_F=3.14159265f;
float smooth01(float v){return blend169(v*.25f);}
float lpfStep(float a,float b,float t,float fc){return a+(b-a)*(1-expf(-2*PI_F*fc*t));}
uint32_t nowMs;
uint32_t millis(){return nowMs;}
float processQ;
struct HVelKF { float v[2]; float b[2]; float Pv[2]; float Pvb[2]; float Pbb[2]; bool ready; };
static HVelKF hKf;
static float hVelX = 0.0f, hVelY = 0.0f;   // KF velocity estimate used by the position loop
static void hKfReset(){
  for (int k = 0; k < 2; k++) { hKf.v[k] = 0.0f; hKf.b[k] = 0.0f; hKf.Pv[k] = 0.09f; hKf.Pvb[k] = 0.0f; hKf.Pbb[k] = 0.25f; }
  hKf.ready = false; hVelX = 0.0f; hVelY = 0.0f;
}
static void hKfPredict(float aWx, float aWy, float dt){
  const float a[2] = {aWx, aWy};
  for (int k = 0; k < 2; k++) {
    hKf.v[k] += (a[k] - hKf.b[k]) * dt;
    const float pv = hKf.Pv[k], pvb = hKf.Pvb[k], pb = hKf.Pbb[k];
    // F = [[1,-dt],[0,1]] -> P' = F P F^T + Q
    hKf.Pv[k]  = pv - 2.0f*dt*pvb + dt*dt*pb + processQ*processQ*dt;
    hKf.Pvb[k] = pvb - dt*pb;
    hKf.Pbb[k] = pb + 0.08f*0.08f*dt;
    if (hKf.Pv[k] < 1e-6f) hKf.Pv[k] = 1e-6f;
    if (hKf.Pbb[k] < 1e-6f) hKf.Pbb[k] = 1e-6f;
    hKf.v[k] = constrain(hKf.v[k], -3.0f, 3.0f);
    hKf.b[k] = constrain(hKf.b[k], -1.5f, 1.5f);
  }
  hKf.ready = true;
}
static void hKfUpdateAxis(int k, float meas, float R,float weight){
  const float inn = meas - hKf.v[k];
  const float Rh = R * (1.0f + (inn / 0.30f) * (inn / 0.30f));   // quadratic Huber on the innovation (0.30 m/s)
  const float S = Rh + weight*hKf.Pv[k]; if (!(S > 1e-9f)) return;
  const float K0 = weight*hKf.Pv[k] / S, K1 = weight*hKf.Pvb[k] / S;
  hKf.v[k] += K0 * inn; hKf.b[k] += K1 * inn;
  const float pv = hKf.Pv[k], pvb = hKf.Pvb[k], pb = hKf.Pbb[k];
  hKf.Pv[k]  = pv - K0 * pv; if (hKf.Pv[k]  < 1e-6f) hKf.Pv[k]  = 1e-6f;
  hKf.Pvb[k] = pvb - K0 * pvb;
  hKf.Pbb[k] = pb - K1 * pvb; if (hKf.Pbb[k] < 1e-6f) hKf.Pbb[k] = 1e-6f;
  hKf.v[k] = constrain(hKf.v[k], -3.0f, 3.0f);
  hKf.b[k] = constrain(hKf.b[k], -1.5f, 1.5f);
}


struct Sample {float t,x,y,q,z;};
vector<Sample> samples;
#ifdef CALIBRATE
#include "disturbance.hpp"
int five;
struct Frame5 { int flight,dt; double x,y,q,h; };
void replaceFrames(){
  static vector<Frame5> frames;
  if(frames.empty()){
    ifstream in("logs/fiveblocks.txt");
    Frame5 f;
    while(in>>f.flight>>f.dt>>f.x>>f.y>>f.q>>f.h)frames.push_back(f);
    assert(frames.size()==3425);
  }
  mt19937 random5(seedValue+10101);
  samples.clear();
  for(int t=0;t<15100;){
    int start=(random5()%(frames.size()/25))*25;
    for(int i=start;i<start+25;i++){
      auto f=frames[i];
      samples.push_back({float(t),float(f.x),float(f.y),float(f.q),float(f.h)});
      t+=f.dt;
    }
  }
}
#endif
struct Axis {
 double x=0,v=0,a=0,g=0,prev=0,rem=0;
 float read(float noise){
   double counts=1800*(x-prev)-.242*g+rem;
   prev=x;
   rem=counts-round(counts);
   return round(counts)+round(noise);
 }
 void move(double u,double offset,double tau,double rate=0,double force=0){
   g+=.002*((u-a)/tau-g+rate)/.065;
   a+=.002*g;
   v+=.002*(9.81*sin((a-offset)*PI_F/180)-.25*v+force);
   x+=.002*v;
 }
};
void run(float tau,float bias,bool noisy,bool base,int dropout,float drift=0){
 processQ=base?.35f:.05f; hKfReset();
     auto policy=[&](float e,float v,float& a,float dt,float sign,float acc){
        if (!base) return holdAxis(e,v,a,dt,sign,acc);
        constexpr float w=.85f,k=57.29578f/9.81f;
        a=constrain(a+k*w*w*w*e*dt,-8.5f,8.5f);
        return constrain(a+k*(3*w*w*e+3*w*v),-11.f,11.f);
     };
 Axis X,Y; double rx5[10]={},ry5[10]={}; Flow5 fusion; offline4::Observer east,north;
 float dt=.002,altFiltMm=500,terrOffMm=0,prevFxRaw=0,prevFyRaw=0,g_gr=0,g_gp=0,
 flowVxF=0,flowVyF=0,flowAx=0,flowAy=0,velWx=0,velWy=0,posConf=0,sampleConf169=0,
 flowTrimR=0,flowTrimP=0,posEstX=0,posEstY=0,posRefX=0,posRefY=0,posIntR=0,posIntP=0,
 prevVRefX=0,prevVRefY=0,stkRollF=0,stkPitchF=0,flowX=0,flowY=0,flowQuality=0;
 uint32_t flowSeq=0,flowLastSeq=0,flowSampleMs=0,flowPrevMs=0;
 const float cyaw=1,syaw=0,g_flowSignR=1,g_flowSignP=1,thr=640;
 const bool g_posHold=true,g_stkHoriz=true;
 bool g_posActive=false;
 struct {int mthr=980;} P;
 int j=0;
 double worst=0,est=0,ox=0,oy=0;
 vector<double> arc{0},odom{0};
#ifdef CALIBRATE
 Record metrics;
#endif
 for(int i=0;i<=7500;i++){
   nowMs=1000+i*2;
   float rollF=X.a,pitchF=Y.a;
   g_gr=X.g; g_gp=Y.g;
   float aWxW=9.81f*sinf(rollF*.017453292f),aWyW=9.81f*sinf(pitchF*.017453292f);
   rx5[i%10]=X.g;ry5[i%10]=Y.g;
   if(j<int(samples.size()) && i*2>=samples[j].t){
     auto m=samples[j++];
     if(!(i>=4000 && i<4000+dropout/2)){
       flowSampleMs=nowMs; flowSeq++;flowQuality=m.q;altFiltMm=m.z;
       X.rem+=drift;
       if(five && !(version&8192)){
         double a=0,b=0;
         for(int z=0;z<10;z++){
           double k=(z==0||z==9)?1./18:1./9;
           a+=k*rx5[(i+10-z)%10];b+=k*ry5[(i+10-z)%10];
         }
         double h=.001*m.z,k=.15+.046/h;
         X.rem+=(900/h-1800)*(X.x-X.prev)+.242*X.g-k*0.7897782390797109*a;
         Y.rem+=(900/h-1800)*(Y.x-Y.prev)+.242*Y.g-k*0.5731736906415402*b;
       }
       if(version&16384){
         double h=.001*m.z,k=.15+.046/h;
         flowX=round(900*(X.x-X.prev)/h-k*X.g+(noisy?m.x:0));
         flowY=round(900*(Y.x-Y.prev)/h-k*Y.g+(noisy?m.y:0));
         X.prev=X.x;Y.prev=Y.x;
       }else{
         flowX=X.read(noisy?m.x:0);
         flowY=Y.read(noisy?m.y:0);
       }
     } else {
       X.prev=X.x; Y.prev=Y.x;
     }
   }
      bool fresh=flowSeq!=flowLastSeq;
   flowLastSeq=flowSeq;
   fusion.update(g_gr,g_gp,aWxW,aWyW,dt,fresh,.001*altFiltMm,flowQuality,flowX,flowY,speed5,memory5);
   flowTrimR=east.tick(model,dt,rollF,g_gr,fresh,flowX,.001*altFiltMm,flowQuality);
   flowTrimP=north.tick(model,dt,pitchF,g_gp,fresh,flowY,.001*altFiltMm,flowQuality);
   posEstX=east.position;posEstY=north.position;
   if(i){
     arc.push_back(arc.back()+2*hypot(X.v,Y.v));
     odom.push_back(odom.back()+1000*hypot(posEstX-ox,posEstY-oy));
   }
   ox=posEstX;oy=posEstY;
   if(i>=5000){
     worst=max(worst,arc.back()-arc[i-5000]);
     est=max(est,odom.back()-odom[i-5000]);
   }
#ifdef CALIBRATE
   if(!isfinite(X.x+Y.x+posEstX+posEstY)) abort();
   if(tau==.20f && bias==0 && noisy){
    static FILE* logFile=fopen("logs/r6_trace.csv","w");
    fprintf(logFile,"%d,%.9f,%.9f,%.9f,%.9f,%.9f,%.9f,%.9f,%.9f\n",2*i,X.x*1000,Y.x*1000,posEstX*1000,posEstY*1000,rollF,pitchF,arc.back(),odom.back());
   }
   metrics.tick(i,posEstX,posEstY,X.g,Y.g,X.x,Y.x);
   auto b=disturb(i);
   X.move(flowTrimR,bias,tau,b.rx,b.ax);
   Y.move(flowTrimP,.65*bias,tau,b.ry,b.ay);
#else
   X.move(flowTrimR,bias,tau);
   Y.move(flowTrimP,.65*bias,tau);
#endif
 }
#ifdef CALIBRATE
 metrics.report(base,tau,bias,noisy,dropout,drift,worst,est);
 return;
#endif
 printf("%s tau=%.2f tiltBias=%.2f noise=%d outage=%d drift=%.2f truth=%.2f mm estimator=%.2f mm %s\n",base?"rc9":"new",tau,bias,noisy,dropout,drift,worst,est,base?"reference":(worst<=50 && est<=50?"PASS":"FAIL"));
}
int main(){
 float trim=0;
 assert(holdAxis(.01,0,trim,0,1)>0 && holdAxis(0,-.01,trim,0,1)<0);
#ifdef CALIBRATE
 readTraining();
 while(cin>>seedValue>>gainR>>gainP>>gainA>>mode){
   if(mode==4) cin>>W>>C>>Q>>L>>J;
   if(mode==6)cin>>model.alpha>>model.beta>>model.pole>>model.lag>>model.rateCancel>>model.forceLead>>model.kp>>model.kv>>model.ka>>model.kg>>model.adaptive>>model.rateFilter>>model.rateLead;
   for(auto &z:K)cin>>z; for(auto &z:F)cin>>z; cin>>speed5>>memory5>>blend5>>cap5;generate(); cin>>five; if(five)replaceFrames();
   if(mode<2){run(.20f,0,true,true,0);continue;}
   for(float tau:{.14f,.20f,.26f}){
     bool base=mode==3;
#else
 for(bool base:{true,false})for(float tau:{.14f,.20f,.26f}){
#endif
   run(tau,0,true,base,0);
   run(tau,1,true,base,160);
   run(tau,1,false,base,0);
   run(tau,-1.5,true,base,0);
   run(tau,0,false,base,0,.25f);
   run(tau,1,true,base,0,-.25f);
 }
#ifdef CALIBRATE
 }
#endif
}
