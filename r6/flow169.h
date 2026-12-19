#pragma once
#include <stdint.h>
#include <math.h>
// 100 ms is the existing flow freshness scale. Preserve nominal 20 ms samples.
static inline float trust169(float sample,uint32_t ageMs){
 float a=ageMs*.01f;
 return sample/(1.f+(a*a)*(a*a));
}
static inline float blend169(float c){
 float x=fminf(1.f,fmaxf(0.f,c*4.f));
 return x*x*(3.f-2.f*x);
}
// Convex interpolation between old healthy tracking and passive decay.
// Unlike repeated injection of a weak target, steady authority is bounded by blend.
static inline float trim169(float old,float target,float c,float dt){
 float w=blend169(c),decay=expf(-dt*12.f);
 float keep=w*(1.f-c)*expf(-dt*8.f)+(1.f-w)*decay;
 return keep*old+(1.f-keep)*w*target;
}
