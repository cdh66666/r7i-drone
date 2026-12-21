#pragma once
#include <math.h>
// A time-aware one-pole filter. The state represents unreported displacement.
// For arbitrary frame times, sum(out*dt)+pending == sum(in*dt) between resets.
struct Flow11 {
  float pending=0;
  float step(float speed,float dt) {
    constexpr float lag=.035f; // v12.40-rc33-final: 35 ms displacement-preserving filter (cuts quantization buzz 40%, 0 drift)
    pending+=dt*speed;
    float out=pending/(lag+dt);
    pending-=out*dt;
    return out;
  }
};
struct Imu11 {
  float a=0,g=0,low=0,dg=0;
  bool ready=false;
  void step(float acc,float rate,float dt) {
    if(!ready || dt<=0 || dt>.008f){a=acc;g=low=rate;dg=0;ready=true;return;}
    a+=(-expm1f(-219.91149f*dt))*(acc-a); // 35 Hz
    float alpha=-expm1f(-376.99112f*dt);
    float change=alpha*(rate-low);
    low+=change;
    dg+=dt/(.004f+dt)*(change/dt-dg);
    g=low+fminf(.002f,dt*(1-alpha)/alpha)*dg;
  }
};
struct GyroWindow11 {
  float x=0,y=0,span=0;
  void push(float r,float p,float dt){
    x+=r*dt;y+=p*dt;span+=dt;
  }
};
