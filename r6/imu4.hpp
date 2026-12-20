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
#ifdef PLAN_A
 bool level=false,predictive=false;
 double trimLP=0,feed=0,stickPrev=0,refAcc=0;
 bool shaped=false;
 double leadState=0,stickLP=0;
 double trimTime=.09,fastPart=.5,brake=.8,follow=.9;
 void reference(double stick){
    // Only current and previous velocity commands, no access to release time.
    double a=clamp((stick-stickPrev)/dt3,-.32,.32);
    refAcc+=dt3/(.045+dt3)*(a-refAcc);
    if(shaped){
      stickLP+=dt3/(.015+dt3)*(stick-stickLP);
      feed=follow*p4.kv*stickLP+(brake+.015*follow*p4.kv)*refAcc;
    }else feed=follow*p4.kv*stick+brake*refAcc;
    // Preserve the remaining velocity change when the stick snaps to zero.
    // Otherwise a one-tick derivative clip discards almost the whole brake impulse.
    stickPrev+=a*dt3;
 }
#endif
 bool sync=false;
 double lagArea=0,advance=0,elapsed=0;
#ifdef ORIGIN5
 Memory5 memory;
#endif
 double pos=0,vel=0,b=0,f=0,df=0,seconds=0,area=0,cmd=0,age=0;
 double before=0,since=0,last=0,slope=0,slow=0,gy=0;
 bool seen=false;
 double tick(double tilt,double gyro,double accel,bool fresh,double count,double h,double q,double referencePos=0){
    constexpr double k=9.80665*rad3;
    const auto &p=p4;
    age+=dt3;seconds+=dt3;
#ifdef PLAN_A
    if(shaped)seconds=round(seconds*1e6)*1e-6;
#endif
    // Rotate delayed specific force into the world frame. Slow bias is updated
    // by displacement innovations. The fast path models non-gravity dynamics.
    double delta=accel-b-f;
    f+=dt3/(p.filter+dt3)*clamp(delta,-.8,.8);
    df+=dt3/(.055+dt3)*((f-before)/dt3-df);
    before=f;
    double dv=(9.80665*sin(tilt*rad3)+accel-b)*dt3;
    if(sync){
      elapsed+=dt3;
      double impulse=.0096*clamp(f,-.8,.8);
      dv+=impulse-advance;
      advance=impulse;
    }
#ifdef ORIGIN5
    if(mode5){
      // Three ticks of sensor latency and ~3.6 ms of accelerometer LPF delay.
      // Approximate missing impulse, bounded to reject spikes.
      double lead=.0096*clamp(f,-.8,.8);
      dv+=lead-memory.previous;
      memory.previous=lead;
      memory.age+=dt3;
    }
#endif
    area+=dt3*(vel+.5*dv);
    vel+=dv;
    if(fresh){
      if(seen && seconds>=.008 && seconds<=.04 && q>=25 && h>.12){
        double displacement=(count+(.15+.046/h)*gyro)*h/900.;
        double residual=(displacement-area)/seconds;
        if(sync){
          lagArea=(lagArea*.012+area)/(.012+seconds);
          residual=displacement/seconds-lagArea;
        }
#ifdef ORIGIN5
        if(mode5){
          // Use the same 12 ms displacement filter on predicted frame
          // integrals. No phase mismatch between measurement and prediction.
          memory.filtered=(memory.filtered*.012+area)/(.012+seconds);
          residual=displacement/seconds-memory.filtered;
        }
#endif
        double z=clamp(seconds/.020*.50/h,.6,1.4)*clamp((q-25.)/60.,0.,1.);
        double innovation=z*.115*tanh(residual/.115);
        if(sync){
          double width=(.018+.12*exp(-elapsed/.35))*.020/seconds*h/.50;
          innovation=seconds/.020*width*tanh(residual/width);
        }
#ifdef ORIGIN5
        if(mode5){
          innovation=clamp(seconds/.020,.45,1.8)*clamp((q-25.)/60.,0.,1.)*
                     clamp(residual,-.16,.16);
          if(memory.age<.15)innovation*=flowFraction;
        }
#endif
        vel+=p.vg*innovation;
        double biasGain=sync?p.bg+1.4*exp(-elapsed/.32):p.bg;
        b=clamp(b-biasGain*innovation,-.5,.5);
        age=0;
      }
      #ifdef ORIGIN5
      if(!seen||seconds<.008||seconds>.04||q<25||h<=.12)memory.filtered=0;
      #endif
      if(!seen||seconds<.008||seconds>.04||q<25||h<=.12)lagArea=0;
      area=seconds=0;seen=true;
    }
    pos+=vel*dt3;
    double disturbance=f+clamp(p.lead*df,-.28,.28);
    double target=-(p.kp*(pos-referencePos)+p.kv*vel+p.ff*disturbance)/k;
#ifdef PLAN_A
    if(shaped){
      // Bound the lead driven by isolated sharp changes in specific force.
      // Maintain the DC trim. Keep stick acceleration out of this limiter.
      trimLP+=dt3/(trimTime+dt3)*(f-trimLP);
      leadState+=dt3/(.018+dt3)*(df-leadState);
      double assist=.19*tanh((fastPart*(f-trimLP)+p.lead*leadState)/.19);
      target=(feed-p.kp*(pos-referencePos)-p.kv*vel-p.ff*(trimLP+assist))/k;
    }else if(level){
      // Keep slow trim authority while limiting tilt driven by rapid force variations.
      trimLP+=dt3/(trimTime+dt3)*(disturbance-trimLP);
      target+=(feed+p.ff*(1-fastPart)*(disturbance-trimLP))/k;
    }
#endif
#ifdef ORIGIN5
    if(mode5)target-=p.kp*velocityCorrection*vel/k;
#endif
    gy+=dt3/(.018+dt3)*(gyro-gy);
    double u=tilt+p.inner*(target-tilt)-p.damp*gyro-p.rate*(gyro-gy);
#ifdef PLAN_A
    if(predictive)u=target;
#endif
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
