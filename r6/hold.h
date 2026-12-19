#pragma once
#include <cmath>
#include <stdint.h>

// World frame, metres and seconds. Positive tilt accelerates towards +axis.
// (s+c)(s²+2*w*s+w²), with trim clamped before the attitude loop.
inline float holdAxis(float ep,float ev,float &trim,float trimDt,float sign,float accel=0){
  constexpr float w=3.2f,c=1.6f,deg=57.29578f/9.81f;
  const float predicted=ev-.14f*fminf(1.f,fmaxf(-1.f,accel));
  const float pd=sign*deg*((w*w+2*w*c)*ep+(2*w+c)*predicted);
  const float step=sign*deg*c*w*w*ep*trimDt;
  if ((pd+trim<11 || step<0) && (pd+trim>-11 || step>0))
    trim=fminf(8.5f,fmaxf(-8.5f,trim+step));
  return fminf(11.f,fmaxf(-11.f,pd+trim));
}

struct LandingContact {
  uint32_t start=0,last=0,seq=0;
  unsigned samples=0;
  bool confirmed=false;
  bool update(bool landing,bool ready,uint32_t now,uint32_t id,int range,float z,float vz){
    if (!landing) { *this=LandingContact{}; return false; }
    if (confirmed) return true;
    if (!ready || !(range>0 && range<=32 && z>=0 && z<=38 && fabsf(vz)<=80)) {
      samples=0; seq=id; return false;
    }
    if (now-last>90) samples=0;
    if (seq!=id) {
      if (!samples) start=now;
      last=now;
      seq=id;
      if (++samples>=4 && now-start>=120) confirmed=true;
    }
    return confirmed;
  }
};
