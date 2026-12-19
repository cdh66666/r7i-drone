#pragma once
#include <array>
// Plant-side emulation only. Two noisy delayed horizontal specific force channels.
// No absolute position, velocity, bias or external-force signal reaches Fusion4.
struct Accelerometer {
  double buffer[16]={},old=0,bias=0,drift=0;
  int ptr=0;
  double sense(double velocity,double measuredTilt,double tiltError,mt19937& rng,double mult){
    normal_distribution<double> n;
    double a=(velocity-old)/dt3;
    old=velocity;
    double trueTilt=rad3*(measuredTilt-tiltError);
    double specific=a*cos(trueTilt)-9.80665*sin(trueTilt);
    drift=.996*drift+.0006*n(rng)*mult;
    buffer[ptr]=round(1000*(specific+bias+drift+.065*mult*n(rng)))*.001;
    double z=buffer[(ptr+16-3)%16];
    ptr=(ptr+1)%16;
    return z;
  }
};
struct Params4{
 double kp,kv,inner,damp,ff,lead,filter,vg,bg,rate,slew;
} p4;
struct Fusion4 {
 double pos=0,vel=0,b=0,f=0,df=0,seconds=0,area=0,cmd=0,age=0;
 double before=0,since=0,last=0,slope=0,slow=0,gy=0;
 bool seen=false;
 double tick(double tilt,double gyro,double accel,bool fresh,double count,double h,double q){
    constexpr double k=9.80665*rad3;
    const auto &p=p4;
    age+=dt3;seconds+=dt3;
    // Rotate delayed specific force into the world frame. Slow bias is updated
    // by displacement innovations. The fast path models non-gravity dynamics.
    double delta=accel-b-f;
    f+=dt3/(p.filter+dt3)*clamp(delta,-.8,.8);
    df+=dt3/(.055+dt3)*((f-before)/dt3-df);
    before=f;
    double dv=(9.80665*sin(tilt*rad3)+accel-b)*dt3;
    area+=dt3*(vel+.5*dv);
    vel+=dv;
    if(fresh){
      if(seen && seconds>=.008 && seconds<=.04 && q>=25 && h>.12){
        double displacement=(count+(.15+.046/h)*gyro)*h/900.;
        double residual=(displacement-area)/seconds;
        double z=clamp(seconds/.020*.50/h,.6,1.4)*clamp((q-25.)/60.,0.,1.);
        double innovation=z*.115*tanh(residual/.115);
        vel+=p.vg*innovation;
        b=clamp(b-p.bg*innovation,-.5,.5);
        age=0;
      }
      area=seconds=0;seen=true;
    }
    pos+=vel*dt3;
    double disturbance=f+clamp(p.lead*df,-.28,.28);
    double target=-(p.kp*pos+p.kv*vel+p.ff*disturbance)/k;
    gy+=dt3/(.018+dt3)*(gyro-gy);
    double u=tilt+p.inner*(target-tilt)-p.damp*gyro-p.rate*(gyro-gy);
    double authority=clamp((.22-age)/.12,0.,1.);
    cmd+=clamp(clamp(u*authority,-11.,11.)-cmd,-p.slew*dt3,p.slew*dt3);
    return cmd;
 }
};
// Two-pole Butterworth high pass, bilinear transform at 500 Hz.
struct HP4{
 double x1=0,x2=0,y1=0,y2=0,power=0;
 void step(double x,double hz,int i){
   double k=tan(3.141592653589793*hz*.002),a=1/(1+sqrt(2.)*k+k*k);
   double y=a*(x-2*x1+x2-2*(k*k-1)*y1-(1-sqrt(2.)*k+k*k)*y2);
   x2=x1;x1=x;y2=y1;y1=y;
   if(i>=250)power+=y*y;
 }
};
