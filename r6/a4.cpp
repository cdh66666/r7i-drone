// Standalone A3/A4 paired bench. No generated C++ control loop.
#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <vector>
using namespace std;
struct Sample {float t,x,y,q,z;};
vector<Sample> samples;
#include "disturbance.hpp"
#include "../firmware/r7i_flight_cam/sensor11.h"
struct Rotation5 {
  double h[10]={}; int n=0;
  void push(double v){h[n]=v;n=(n+1)%10;}
  double mean()const{
    double sum=0;
    for(int j=0;j<10;j++)sum+=h[(n+j)%10]*(j==0||j==9?1.:2.);
    return sum/18;
  }
};
struct Axis {
  double x=0,v=0,a=0,g=0,prev=0,rem=0;
  Rotation5 history;
  float read(bool exposure,float z,double scale,double noise){
    if(exposure){
      double h=.001*z;
      rem+=(900/h-1800)*(x-prev)+.242*g-(.15+.046/h)*scale*history.mean();
    }
    double counts=1800*(x-prev)-.242*g+rem;
    prev=x;rem=counts-round(counts);
    return round(counts)+round(noise);
  }
};
#define PLAN_A
#include "drive.hpp"
#include "flow3.hpp"
#include "imu4.hpp"
struct Frame {int flight,dt;double x,y,q,h;};
void schedule(bool exposure){
  generate();
  if(!exposure)return;
  static vector<Frame> frames;
  if(frames.empty()){
    ifstream in("logs/fiveblocks.txt");Frame f;
    while(in>>f.flight>>f.dt>>f.x>>f.y>>f.q>>f.h)frames.push_back(f);
    assert(frames.size()==3425);
  }
  mt19937 rng(seedValue+10101);
  samples.clear();
  for(int t=0;t<15100;){
    int start=(rng()%(frames.size()/25))*25;
    for(int i=start;i<start+25;i++){
      auto f=frames[i];
      samples.push_back({float(t),float(f.x),float(f.y),float(f.q),float(f.h)});
      t+=f.dt;
    }
  }
}
struct Channel {
  Fusion4 state;
  Imu11 imu;
  Optical3 optical;
  Flow11 filter;
  float command=0;
  double raw=0,out=0;
  Channel(){
    state.level=state.predictive=state.sync=optical.rawRotation=true;
    state.trimTime=.36;state.fastPart=.5;state.brake=.72;state.follow=.975;
  }
  void step(float tilt,double rate,double accel,bool fresh,float count,double h,
            double q,double scale,double elapsed,double reference){
    imu.step(accel,rate,dt3);
    count=optical.correct(rate,tilt,fresh,count,h,q,scale);
    if(fresh){
      double k=.15+.046/h;
      count+=k*(rate-imu.g);
      if(elapsed>=.008 && elapsed<=.04 && q>=25){
        raw=(count+k*imu.g)*h/(900*elapsed);
        out=filter.step(raw,elapsed);
        count=out*900*elapsed/h-k*imu.g;
      }else filter={};
    }
    command=state.tick(tilt,imu.g,imu.a,fresh,count,h,q,reference);
  }
};
struct Height {
  double z=500,v=0,iz=0,iv=0;
  double step(int i,double az,double range,double tilt){
    if(i){v+=dt3*az;z+=dt3*v;}
    if(i%20==0){
      double dz=range*tilt-z;
      z+=.22*dz;v+=.60*dz;
    }
    iz=clamp(iz+(500-z)*1.11*dt3,-180.,180.);
    double ev=clamp(2.63*(500-z)+iz,-500.,500.)-v;
    iv=clamp(iv+.23*ev*dt3,-140.,180.);
    double slope=(gainRPM[0]+gainRPM[1]+gainRPM[2]+gainRPM[3])/(4*hoverRPM);
    double boost=min(16.,(1/sqrt(max(.75,tilt))-1)/slope);
    double u=round(clamp(640+.55*ev+iv-.0075*az+boost,460.,930.))-640;
    return pow(1+slope*u,2);
  }
};
double pilot(int route,double t){
  if(!route)return 0;
  auto ramp=[](double x){return clamp(x/.5,0.,1.);};
  auto pulse=[&](double x){return route==1?ramp(x)-ramp(x-2.5):(x<3?ramp(x-.25):0.);};
  return .10*(pulse(t-2)-pulse(t-8));
}
struct Scenario {double bias;bool noise;int dropout;double drift;};
constexpr Scenario cases[]={{0,true,0,0},{1,true,160,0},{1,false,0,0},
                            {-1.5,true,0,0},{0,false,0,.25},{1,true,0,-.25}};
void run(bool upgraded,bool exposure,int route,int scenario,double lag,int delay,int disable,
         string trace,Channel x,Channel y){
  auto [bias,noise,dropout,drift]=cases[scenario];
  Axis X,Y;
  RotorPlant body(142.9,.094,lag/50,delay);
  for(auto &s:body.servo){s.wn=p4.inner;s.damping=p4.damp;s.boost=p4.rate;}
  x.state.shaped=y.state.shaped=upgraded;
  Height height;
  Accelerometer ax,ay;
  mt19937 zr(seedValue+419),vib(seedValue+639),rng(seedValue+51291);
  normal_distribution<double> zn,jitter(0,.55),init(0,.025);
  ax.bias=init(rng);ay.bias=init(rng);
  double track=0,elapsed=0,peak=0,peakZ=0,worst=0,stop=0,err=0,peakRoll=0,rough=0;
  double ox=0,oy=0,odom=0,last[4]={};
  vector<double> arc(7501);
  HP4 hp[3];
  double lp=0;
  size_t j=0;
  FILE *log=trace=="-"?nullptr:fopen(trace.c_str(),"w");
  assert(log||trace=="-");
  static FILE *roll=getenv("ROLL4")?fopen(getenv("ROLL4"),"wb"):nullptr;
  float h=500;
  for(int i=0;i<=7500;i++){
    float r=X.a,p=Y.a;
    double actualR=X.a-bias,actualP=Y.a-.65*bias;
    double az=body.az+70*zn(zr)+12;
    double range=i%20?0:round(body.z/(cos(actualR*rad3)*cos(actualP*rad3))+4*zn(zr));
    body.collective=height.step(i,az,range,cos(r*rad3)*cos(p*rad3));
    X.history.push(X.g);Y.history.push(Y.g);
    bool fresh=false;
    float dx=0,dy=0,q=0;
    if(j<samples.size() && 2*i>=samples[j].t){
      auto m=samples[j++];
      if(i>=4000 && i<4000+dropout/2){X.prev=X.x;Y.prev=Y.x;}
      else{
        fresh=true;q=m.q;h=height.z;X.rem+=drift;
        dx=X.read(exposure,body.z,.7897782390797109,noise?m.x:0);
        dy=Y.read(exposure,body.z,.5731736906415402,noise?m.y:0);
      }
    }
    double a=ax.sense(X.v,r,bias,rng,1),b=ay.sense(Y.v,p,.65*bias,rng,1);
    double gx=X.g+jitter(vib),gy=Y.g+jitter(vib);
    double stick=pilot(route,i*dt3);
    x.state.reference(stick);track+=stick*dt3;
    elapsed+=upgraded?dt3:float(dt3);
    if(upgraded)elapsed=round(elapsed*1e6)*1e-6;
    bool accepted=fresh && elapsed>=.008 && elapsed<=.04 && q>=25;
    x.step(r,gx,a,fresh,dx,h*.001,q,.79,elapsed,track);
    y.step(p,gy,b,fresh,dy,h*.001,q,.57,elapsed,0);
    if(fresh)elapsed=0;
    double ex=x.state.pos,ey=y.state.pos;
    if(i){
      arc[i]=arc[i-1]+2*hypot(X.v,Y.v);
      odom+=1000*hypot(ex-ox,ey-oy);
      for(int k=0;k<4;k++)rough+=pow(body.rpm[k]-last[k],2);
    }
    copy(body.rpm,body.rpm+4,last);ox=ex;oy=ey;
    if(i>=5000)worst=max(worst,arc[i]-arc[i-5000]);
    if((i>2500&&i<=3250)||(i>5500&&i<=6250))stop+=2*abs(X.v);
    peak=max(peak,1000*hypot(X.x-track,Y.x));
    peakZ=max(peakZ,abs(body.z-500));peakRoll=max(peakRoll,abs(actualR));
    err+=pow(X.x-ex,2)+pow(Y.x-ey,2);
    hp[0].step(X.g,10,i);hp[1].step(Y.g,10,i);
    lp+=dt3/(.05+dt3)*(r-lp);hp[2].step(lp,.3,i);
    if(roll)fwrite(&actualR,sizeof(double),1,roll);
    if(log){
      fprintf(log,"%d",2*i);
      for(double z:vector<double>{X.x*1000,Y.x*1000,ex*1000,ey*1000,actualR,actualP,arc[i],odom,
        body.rpm[0],body.rpm[1],body.rpm[2],body.rpm[3],a,b,x.state.f,y.state.f,X.g,Y.g,gx,gy,
        x.imu.g,y.imu.g,x.imu.a,y.imu.a,x.raw,y.raw,x.out,y.out,double(accepted),body.z,height.z,
        x.command,y.command,dx,dy,q,track*1000})fprintf(log,",%.9f",z);
      fputc('\n',log);
    }
    Error w=disturb(i);
    if(disable&1)w.ax=w.ay=0;
    if(disable&2)w.rx=w.ry=0;
    body.step(X,Y,x.command,y.command,bias,.20,w,x.imu.g,y.imu.g);
  }
  if(log)fclose(log);
  cout<<worst<<" "<<peak<<" "<<peakRoll<<" "<<sqrt((hp[0].power+hp[1].power)/7251)
      <<" "<<stop<<" "<<peakZ<<" "<<sqrt(rough/30000)<<" "<<body.clips<<" "<<1000*sqrt(err/7501)<<" "<<sqrt(hp[2].power/7251)<<endl;
}
int main(){
  readTraining();gainR=1.1;gainP=1;gainA=1.1;mode=6;
  int model,route,scenario,version,delay,disable;
  double lag;string trace;
  while(cin>>seedValue>>model>>route>>scenario>>version>>lag>>delay>>disable>>trace){
    Channel x;
    p4={4,4.3,41,1.1,.86,.09,.03,.09,.35,14,1200};
    if(version)cin>>p4.kp>>p4.kv>>p4.inner>>p4.damp>>p4.ff>>p4.lead>>p4.filter>>p4.rate
      >>x.state.trimTime>>x.state.fastPart;
    assert(cin.good() && scenario>=0 && scenario<6);
    schedule(model);
    run(version,model,route,scenario,lag,delay,disable,trace,x,x);
  }
}
