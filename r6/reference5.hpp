#pragma once
// Simulated forward camera. Known vertical target, constant height and yaw.
struct Pixels5 {
 double u[4],v[4];
 bool valid=false;
};
struct Ground5 {
 static constexpr double focal=420.,range=.50,halfWidth=.20;
 static Pixels5 expose(double x,double y,double r,double p,mt19937 &rng){
   Pixels5 z;
   normal_distribution<double> n(0,.32);
   double cr=cos(r),sr=sin(r),cp=cos(p),sp=sin(p);
   for(int j=0;j<4;j++){
     double a=(j&1?halfWidth:-halfWidth)-x,b=(j&2?.16:-.16),d=range-y;
     double m=cp*b-sp*d,w=sp*b+cp*d;
     double l=cr*a-sr*m;
     m=sr*a+cr*m;
     if(w<.1)return z;
     z.u[j]=round(8*(focal*l/w+n(rng)))/8;
     z.v[j]=round(8*(focal*m/w+n(rng)))/8;
     if(abs(z.u[j])>318||abs(z.v[j])>238)return z;
   }
   z.valid=true;
   return z;
 }
 static bool rectify(Pixels5 z,double r,double p,double &x,double &y){
   if(!z.valid)return false;
   double cr=cos(r),sr=sin(r),cp=cos(p),sp=sin(p);
   double center=0,width=0;
   for(int j=0;j<4;j++){
     double u=z.u[j]/focal,v=z.v[j]/focal,d=cp-sp*(-sr*u+cr*v);
     if(d<.5)return false;
     double ray=(cr*u+sr*v)/d;
     center+=.25*ray;
     width+=(j&1?.5:-.5)*ray;
   }
   if(width<.1)return false;
   double depth=2*halfWidth/width;
   x=-center*depth;
   y=range-depth;
   return true;
 }
};
struct Memory5 {
 double previous=0,delayed=0,filtered=0,velPrior=0,slowBias=0;
 double age=10;
 int fixes=0;
 bool locked=false;
 void capture(double pos){delayed=pos;}
 void fix(double &pos,double &vel,double &bias,double measured,double gain){
   // Innovation at exposure time. Propagate correction, not stale position.
   double innovation=measured-delayed;
   if(abs(innovation)>.065){locked=false;return;}
   double e=clamp(innovation,-.020,.020);
   pos+=gain*e;
   bool startup=fixes++<15;
   vel+=gain*(startup?10:3)*e;
   bias=clamp(bias-gain*(startup?30:6)*e,-.50,.50);
   age=0;locked=true;
 }
};
int mode5;
double fixGain,velocityCorrection,flowFraction;
