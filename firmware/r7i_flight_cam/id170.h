#pragma once
#include <stdint.h>
#include <math.h>
#include "wave170.h"
// v12.30 short test: wait 5 s, then 2 s cosine ramp-in + 3 x 10 s (16 tones on 0.1 Hz grid) + 2 s ramp-out = 34 s.
// Same state machine and identInfo bit layout as id168.h (analyzer must use 10 s period / 16-point grid).
struct Guard168 {
 bool flow,alt,pos,landing,fault,stop,link,thrust,quiet,battery,limited,attitude,range,timing;
 uint8_t reason() const {
   return !flow?1:!alt?2:!pos?3:landing?4:fault?5:stop?6:!link?7:!thrust?8:!quiet?9:
     battery?11:limited?12:!attitude?13:!range?14:!timing?15:0;
 }
};
struct Id170 {
 enum { WAIT_MS = 5000, RUN_MS = 34000, RAMP_MS = 2000, SEG_MS = 10000 };
 uint32_t start=0,last=0;
 uint8_t axis=0,state=0,reason=0,period=0;
 int r=0,p=0;
 uint16_t info() const {return state|(reason<<2)|((reason==10)<<6)|(axis<<7)|(period<<9);}
 void tick(uint32_t now,bool armed,int request,const Guard168 &g){
   r=p=period=0;
   if(!armed){*this=Id170{};return;}
   if(state==3)return;
   if(!axis){if(request!=1&&request!=2)return;axis=request;}
   uint8_t bad=g.reason();
   if(request!=axis)bad=6;
   if(state && uint32_t(now-last)>10)bad=15;
   last=now;
   if(bad){
     // Before acquisition the aircraft may still be on the ground.
     if(state || bad==6 || bad==5 || bad==11){state=3;reason=bad;}
     return;
   }
   if(!state){state=1;start=now;return;}
   if(state==1){if(uint32_t(now-start)<WAIT_MS)return;state=2;start=now;}
   uint32_t t=now-start;
   if(t>=RUN_MS){state=3;reason=10;return;}
   uint32_t edge=t<(RUN_MS/2)?t:(RUN_MS-t);
   float w=edge>=RAMP_MS?1.f:.5f-.5f*cosf(3.14159265358979f*float(edge)/float(RAMP_MS));
   if(t>=RAMP_MS && t<RAMP_MS+3*SEG_MS)period=1+(t-RAMP_MS)/SEG_MS;
   int v=lrintf(w*wave170[(t%SEG_MS)/2]);
   if(axis==1)r=v;else p=v;
 }
};
