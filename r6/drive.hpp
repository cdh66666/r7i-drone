#pragma once
#include "drive_fit.hpp"
constexpr double dt3=.002,rad3=.0174532925199433,arm3=.047,m0=.1429;
struct RotorPlant {
#ifdef PLAN_A
  double z=500,vz=0,az=0,collective=1;
#endif
  // FL FR RL RR. Fixed reference calibration, even when payload is varied.
  double rpm[4]={hoverRPM,hoverRPM,hoverRPM,hoverRPM};
  double pending[32][4]={},mass,ir,ip,tMotor;
  int delay,head=0,clips=0;
  double driveLead=0;
  static constexpr double kT=m0*9.80665/(4*hoverRPM*hoverRPM);
  static constexpr double sR[4]={1,-1,1,-1},sP[4]={1,1,-1,-1};
  RotorPlant(double grams,double side,double motorScale,int delaySteps){
    mass=grams*.001;
    double cell=mass-.0779,r=.0105,z=.033;
    double c=.0779*side*side/12+.0779*cell/mass*z*z;
    ir=c+cell*r*r/2;
    ip=c+cell*(3*r*r+.07*.07)/12;
    tMotor=lagSec*motorScale;delay=delaySteps;
    assert(mass>.0779 && delay>=0 && delay<32);
    for(auto &row:pending)for(auto &x:row)x=hoverRPM;
  }
  void step(Axis& X,Axis& Y,double ur,double up,double bias,double tau,Error w,double rateX=NAN,double rateY=NAN){
    // Measured rate feedback and a filtered derivative in the inner loop.
    // This regulator is common to both controllers. No disturbance preview.
    double tr=servo[0].demand(X.a,isfinite(rateX)?rateX:X.g,ur,tau,9.95310e-5,driveLead);
    double tp=servo[1].demand(Y.a,isfinite(rateY)?rateY:Y.g,up,tau,1.24281e-4,driveLead);
    actuate(X,Y,tr,tp,bias,w);
  }
  // The controller issues torques before the test bench applies disturbances.
  void actuate(Axis& X,Axis& Y,double tr,double tp,double bias,Error w){
    double sum=0,mr=0,mp=0;
    for(int j=0;j<4;j++){
      double f=mass*9.80665/4+(sR[j]*tr+sP[j]*tp)/(4*arm3);
#ifdef PLAN_A
      f+=mass*9.80665*(collective-1)/4;
#endif
      double u=(sqrt(max(0.,f)/kT)-offRPM[j])/gainRPM[j];
      clips+=u<0||u>980;
      pending[head][j]=max(0.,offRPM[j]+gainRPM[j]*clamp(u,0.,980.));
      double target=pending[(head+32-delay)%32][j];
      rpm[j]+=(1-exp(-dt3/tMotor))*(target-rpm[j]);
      double thrust=kT*rpm[j]*rpm[j];
      sum+=thrust; mr+=thrust*sR[j]*arm3; mp+=thrust*sP[j]*arm3;
    }
    head=(head+1)%32;
    X.g+=dt3*(mr/rad3+w.rx*9.95310e-5/.065)/ir;
    Y.g+=dt3*(mp/rad3+w.ry*1.24281e-4/.065)/ip;
    X.a+=dt3*X.g; Y.a+=dt3*Y.g;
    double r=(X.a-bias)*rad3,p=(Y.a-.65*bias)*rad3;
#ifdef PLAN_A
    az=1000*(sum*cos(r)*cos(p)/mass-9.80665)-.25*vz;
    vz+=dt3*az;z+=dt3*vz;
#endif
    X.v+=dt3*(sum*sin(r)*cos(p)+m0*(w.ax-.25*X.v))/mass;
    Y.v+=dt3*(sum*sin(p)+m0*(w.ay-.25*Y.v))/mass;
    X.x+=dt3*X.v;Y.x+=dt3*Y.v;
  }
  struct Servo{
    // A3: model the nominal motor path using issued commands only.
    double wn=0,damping=0,boost=0,queue[7]={},motor=0;
    int cursor=0;
    double predict(double tilt,double rate,double ref){
      constexpr double alpha=.0392105608476768; // 1-exp(-2ms/50ms)
      double acc=motor;
      for(int j=0;j<7;j++){
        acc+=alpha*(queue[(cursor+j)%7]-acc);
        rate+=dt3*acc;
        tilt+=dt3*rate;
        if(!j)motor=acc;
      }
      double aim=wn*wn*(ref-tilt)-2*damping*wn*rate;
      double out=clamp(aim+boost*(aim-acc),-7000.,7000.);
      queue[cursor]=out;
      cursor=(cursor+1)%7;
      return out;
    }
    double last=0,acc=0,filtered=0;
    double demand(double a,double g,double u,double tau,double inertia,double advance){
      if(wn>0)return predict(a,g,u)*inertia*rad3;
      acc+=(dt3/.024)*((g-last)/dt3-acc);last=g;
      double error=((u-a)/tau-g)/.065;
      filtered+=dt3/(.018+dt3)*(error-filtered);
      double demand=error+advance/.018*(error-filtered)-.035*acc/.065;
      return inertia*rad3*demand;
    }
  }servo[2];
};
