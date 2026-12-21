#pragma once
#include <stdint.h>
#include "sensor11.h"

// This state belongs to the flight loop. Neither a page timer nor an isolated
// late packet can reset the deadline or change the hold setpoint.
struct PilotLink12 {
  static constexpr uint32_t waitMs=5000u;
  bool holding=false,landing=false,degraded=false;
  uint32_t lastLive=0,lastNeutral=0,seen=0,badSince=0;
  unsigned good=0;
  int heightCmd=0;
  uint8_t reason=0; // 1 timeout without verified home, 2 navigation, 3 battery
  void descend(uint8_t why){holding=false;landing=true;reason=why;}
  float authority(uint32_t age)const{
    if(holding || landing || age>=650u)return 0.f;
    if(age<=300u)return 1.f;
    const float u=(age-300u)/350.f;
    return 1.f-u*u*(3.f-2.f*u);
  }
  int command(int raw,uint32_t age,bool altitudeMode,bool active,
              uint32_t now,uint32_t seq,bool centered,bool navOk,bool batteryLow){
    if(raw<=0)return 0;
    if(altitudeMode){
      if(landing)return 380;
      if(raw<420)return raw; // explicit descent always wins
      if(!holding && active && age>=650u){
        holding=true;lastLive=now-age;seen=seq;good=0;degraded=false;
        if(!heightCmd)heightCmd=raw;
      }
      if(!holding){heightCmd=raw;return raw;}
      if(navOk)degraded=false;
      else if(!degraded){badSince=now;degraded=true;}
      if(batteryLow)descend(3);
      else if(degraded && now-badSince>=600u)descend(2);
      // No validated home or path source on this airframe. Do not steer
      // toward integrated optical-flow zero when its accumulated error is unknown.
      else if(now-lastLive>=waitMs)descend(1);
      if(landing)return 380;
      if(seq!=seen){
        const bool contiguous=seq-seen==1u && now-lastNeutral<=250u;
        seen=seq;
        // Recover steering immediately on 2 fresh contiguous packets (do not trap pilot if holding a direction key)
        if(age>150u || !navOk)good=0;
        else{
          good=contiguous?good+1:1;lastNeutral=now;
          if(good>=2)holding=false;
        }
      }
      return heightCmd;
    }
    // Preserve the manual-mode throttle failsafe.
    const float t=age*.0005f;
    return (int)lrintf(raw/(1.f+t*t*t*t));
  }
};

// MJPEG shares the radio with the pilot. Use only the newest buffer and
// suspend video on a control gap. Sparse test frames allow a slow link to recover.
struct VideoBudget12 {
  uint32_t slowAt=0;
  bool slow=false;
  void sent(uint32_t now,uint32_t cost){
    if(cost>=95u){slow=true;slowAt=now;}
    else if(cost<55u && now-slowAt>=1500u)slow=false;
  }
  unsigned period(bool armed,uint32_t age,bool waiting)const{
    if(armed && (waiting || age>=180u))return 0;
    if(slow)return 350;
    if(!armed)return 100;
    return age>=90u ? 250 : 125;
  }
};

// Independent low-frequency residual, in equivalent degrees. Compare the
// integrated measured tilt with changes in *observed* velocity. Feeding the
// KF's own prediction back here would count the correction twice.
struct HoverResidual12 {
  float tilt=0,speed=0,estimate=0,trim=0;
  bool seeded=false;
  void update(float measuredTilt,float measuredSpeed,float dt,bool learn){
    if(!learn){seeded=false;estimate=0;return;}
    if(!seeded){tilt=0;speed=measuredSpeed;seeded=true;}
    constexpr float tau=.30f,ku=.171217f;
    float k=dt/(tau+dt);
    tilt+=k*(measuredTilt-tilt);
    speed+=k*(measuredSpeed-speed);
    float residual=tilt+(speed-measuredSpeed)/(tau*ku);
    estimate+=dt/(.16f+dt)*(residual-estimate);
    // Require a persistent error before changing a learned equilibrium.
    // A short noise burst must not translate directly to a roll command.
    const float target=fminf(3.5f,fmaxf(-3.5f,estimate));
    if(fabsf(target-trim)>.12f)
      trim+=fminf(3.0f*dt,fmaxf(-3.0f*dt,(target-trim)*dt/(.14f+dt)));
  }
};

// Smooth only the settled hold. Manual velocity commands and the first part
// of a stop retain the original path. All filter state belongs to one hold.
struct Station12 {
  float quiet=0,weight=0,restore=0,roll=0,pitch=0;
  float releaseTime=0;
  void step(float dt,float pilot,float yaw,float trust,float height,float x,float y){
    if(trust<.65f || height<.25f){
      *this={};return;
    }
    if(fabsf(yaw)>.02f || pilot>.01f){
      *this={};releaseTime=.55f;return;
    }
    if(releaseTime>0.f){releaseTime-=dt;return;}
    quiet=fminf(1.f,quiet+dt);
    auto ramp=[](float s){s=fminf(1.f,fmaxf(0.f,s));return s*s*(3.f-2.f*s);};
    const float settle=ramp((quiet-.40f)/.40f);
    const float displaced=ramp((hypotf(x,y)-.004f)/.010f);
    weight+=(settle-weight)*dt/(.12f+dt);
    restore+=(settle*displaced-restore)*dt/(.12f+dt);
  }
  float target(float request,float measured,float dt,float& filtered)const{
    const float upright=request-weight*.4f*fminf(3.f,fmaxf(-3.f,measured));
    filtered+=(upright-filtered)*dt/(.080f+dt);
    return fminf(11.f,fmaxf(-11.f,request+weight*(filtered-request)));
  }
};

struct Range12 {
  int mm=-1;
  uint8_t status=255;
  uint32_t at=0,seq=0;
  bool nearStable=false;
  int value(uint32_t now)const{
    return status==0 && now-at<250u && mm>=15 && mm<=1300 ? mm : -1;
  }
  bool groundReady(uint32_t now)const{
    return seq && now-at<=100u && status==0 && mm>0 && mm<90 &&
           (mm>=15 || nearStable);
  }
};

// Near returns are evidence of proximity only. Never pass them to value()
// as heights. Called once per physical sample, before publishing the frame.
struct GroundWindow12 {
  int samples[5]={};
  uint32_t times[5]={};
  unsigned next=0,n=0;
  bool push(int mm,uint8_t status,uint32_t at){
    if(status || mm<=0 || mm>22 || (n && at-times[(next+4)%5]>85u))n=0;
    if(status || mm<=0 || mm>22)return false;
    if(n && at-times[(next+4)%5]<15u)return false;
    samples[next]=mm;times[next]=at;next=(next+1)%5;
    if(n<5)++n;
    if(n<5 || at-times[next]<120u)return false;
    int lo=mm,hi=mm;
    for(int x:samples){if(x<lo)lo=x;if(x>hi)hi=x;}
    return hi-lo<=6;
  }
};

// The first commanded climb from a confirmed near floor starts at relative
// z=0. IMU propagation bridges only the blind zone, never a sustained hover.
struct Launch12 {
  bool started=false,relative=false,bridging=false,aborting=false;
  uint32_t start=0,lastSeq=0,lastAt=0;
  int lastMm=0;
  float restBias=0,accel=0;
  unsigned restSamples=0;
  bool begin(const Range12& r,uint32_t now){
    if(!r.groundReady(now))return false;
    started=true; start=now; lastSeq=r.seq;
    relative=bridging=r.mm<15;
    return true;
  }
  void observe(const Range12& r,uint32_t now,float z,float vz){
    if(!bridging || aborting)return;
    const uint32_t elapsed=now-start;
    if(elapsed>=1200u || z>85.f || !r.seq || now-r.at>100u ||
       (elapsed<350u && (r.status || r.mm<=0 || r.mm>=90))){aborting=true;return;}
    if(r.seq==lastSeq)return;
    const bool consecutive=(r.seq-lastSeq==1u && r.at-lastAt>=15u && r.at-lastAt<=85u);
    lastSeq=r.seq;lastAt=r.at;
    const bool plausible=elapsed>=400u && now-r.at<=100u && r.value(now)>=40 &&
      z>3.f && vz>50.f && fabsf(float(r.mm)-z)<100.f;
    if(plausible && consecutive && lastMm>=40 && r.mm-lastMm>=2 && r.mm-lastMm<=120)
      bridging=false;
    lastMm=plausible?r.mm:0;
  }
};

// Velocity reference in earth axes. Release only the part of the old command
// that has disappeared along its previous direction. Never brake a new push.
struct Release12 {
  float x=0,y=0;
  void step(float vx,float vy,float measuredX,float measuredY,float dt,float authority,
            float& refX,float& refY,float& ax,float& ay){
    const float t=.18f;
    ax=ay=0;
    if(authority<.99f){x=vx;y=vy;return;}
    const float speed=hypotf(x,y);
    if(speed>.004f){
      float along=(x*vx+y*vy)/speed;
      float reduction=fmaxf(0.f,speed-fmaxf(0.f,along));
      float forward=fmaxf(0.f,(x*measuredX+y*measuredY)/speed);
      // Advance the hold point during deceleration. Freezing it at release
      // commands a return to a point behind the vehicle after it has stopped.
      constexpr float coastSeconds=.31f;
      float travel=coastSeconds*fminf(reduction,forward)*dt/(t+dt);
      refX=fminf(30.f,fmaxf(-30.f,refX+travel*x/speed));
      refY=fminf(30.f,fmaxf(-30.f,refY+travel*y/speed));
      float a=fminf(.12f,fminf(forward*1.4f,.19f*reduction/t));
      ax=-a*x/speed;ay=-a*y/speed;
    }
    x+=dt/(t+dt)*(vx-x);
    y+=dt/(t+dt)*(vy-y);
  }
};

// One displacement sample spans two successive sensor timestamps. All retained
// state, including the velocity derivative used by Mahony, belongs to this epoch.
struct FlowAxis12 {
  Flow11 filter;
  float input=0, output=0;
  float update(float count,float gyro,float scale,float height,float dt){
    // Counts per deg/s calibrated at 20 ms. Integrate over the actual exposure.
    const float compensated=count+scale*gyro*(dt/.020f);
    // v12.40-rc30-hover: calibrated from real-flight video vs blackbox cross-analysis (13.7cm real vs 8.4cm flow = 1.63x)
    const float speed=compensated*height/(560.f*dt);
    // At 0.5 m, 0.72 m/s already needs 26 counts per 20 ms. Restrict
    // translation after derotation, so rotation cannot consume velocity range.
    const float change=fminf(.333333f,fmaxf(-.333333f,speed-input));
    input=fminf(1.f,fmaxf(-1.f,input+change));
    output=filter.step(input,dt);
    return output;
  }
};
struct FlowFrame12 {
  static constexpr int minQuality=25;
  static constexpr uint32_t maxAgeMs=65;
  GyroWindow11 rates;
  FlowAxis12 x,y;
  float biasR=0.0f, biasP=0.0f; // v12.40-rc31-hover: 1s DC-blocking gyro bias tracker (eliminates phantom drift from gp=-0.5 deg/s!)
  uint32_t seq=0,us=0;
  bool started=false,valid=false;
  float seconds=0;
  enum Result {Waiting,Rejected,Accepted};
  Result step(uint32_t id,uint32_t stamp,bool seen,uint32_t age,int quality,
              float dx,float dy,float r,float p,float dt,float h){
    if(!seen || age>maxAgeMs){
      const float br=biasR, bp=biasP;
      *this=FlowFrame12{};
      biasR=br; biasP=bp;
      return Rejected;
    }
    const float ba = dt / (1.0f + dt);
    biasR += ba * (r - biasR);
    biasP += ba * (p - biasP);
    rates.push(r - biasR, p - biasP, dt);
    if(started && seq==id)return Waiting;
    uint32_t interval=stamp-us;
    valid=started && id-seq==1u && interval>=8000 && interval<=65000 &&
          quality>=minQuality && rates.span>=.006f && rates.span<=.068f &&
          fabsf(rates.span-interval*1.e-6f)<=.00601f;
    seq=id;us=stamp;started=true;
    if(valid){
      seconds=interval*1.e-6f;
      // v12.40-rc32-hover: measured true gyro-flow coupling on this R7i unit (kx=0.154, ky=0.167; old 0.242 over-compensated by 51%!)
      float k=0.160f;
      x.update(dx,rates.x/rates.span,k,h,seconds);
      y.update(dy,rates.y/rates.span,k,h,seconds);
    }else{
      x={};y={};seconds=0;
    }
    rates={};
    return valid?Accepted:Rejected;
  }
  // Measurement trust already adjusts the KF and control authority.
  // Never scale the unit of distance by it. Don't extrapolate through an outage.
  float distanceStep(bool enabled,bool ready,float confidence,uint32_t age,float dt)const{
    return enabled && ready && valid && confidence>0.f && age<=maxAgeMs ? dt : 0.f;
  }
};
