#pragma once
#include <iostream>
#include <random>
#include <iomanip>
int seedValue,mode;
double gainR,gainP,gainA;
double W=3.2,C=1.6,Q=.05,L=.14,J=0;
struct Error {double rx,ry,ax,ay;};
vector<Error> train;
vector<Sample> trainFlow;
int starts[16];
double rotations[16];
void readTraining(){
  ifstream f("logs/cal-train.txt"),m("logs/cal-flow.txt");
  Error e; Sample s;
  while(f>>e.rx>>e.ry>>e.ax>>e.ay) train.push_back(e);
  while(m>>s.t>>s.x>>s.y>>s.q>>s.z) trainFlow.push_back(s);
  assert(train.size()==2500 && trainFlow.size()>200);
  cout<<setprecision(10);
}
Error disturb(int i);
void generate(){
  mt19937 rng(seedValue);
  for(auto &k:starts) k=rng()%2500;
  for(auto &angle:rotations) angle=uniform_real_distribution<double>(0.,6.283185307)(rng);
  if(mode==5){
    ofstream os("logs/f4-forcing.txt");
    for(int i=0;i<7500;i++){
      auto e=disturb(i);
      os<<e.rx<<" "<<e.ry<<" "<<e.ax<<" "<<e.ay<<"\n";
    }
  }
  samples.clear();
  int t=0;
  while(t<15100){
    int j=rng()%(trainFlow.size()-26);
    for(int i=j;i<j+25;i++){
      auto s=trainFlow[i];
      s.t=t;
      samples.push_back(s);
      t+=int(trainFlow[i+1].t-trainFlow[i].t);
    }
  }
}
Error disturb(int i){
  constexpr int block=1250;
  auto e=train[(starts[i/block]+i%block)%train.size()];
  double c=cos(rotations[i/block]),s=sin(rotations[i/block]);
  return {e.rx*gainR,e.ry*gainP,(c*e.ax-s*e.ay)*gainA,(s*e.ax+c*e.ay)*gainA};
}
struct Record{
  double px=0,py=0,qpath=0,sx=0,sy=0,gx=0,gy=0,x2=0,y2=0;
  int n=0;
  void tick(int i,float x,float y,float r,float p,double,double){
    if(i<2500 || (mode==0 && i>5000))return;
    double u=round(x*1000),v=round(y*1000);
    if(n)qpath+=hypot(u-px,v-py);
    px=u;py=v;sx+=u;sy+=v;x2+=u*u;y2+=v*v;gx+=r*r;gy+=p*p;n++;
  }
  void report(bool base,float tau,float bias,bool noisy,int dropout,float drift,double truth,double est){
    cout<<mode<<" "<<seedValue<<" "<<gainR<<" "<<gainP<<" "<<gainA<<" "<<tau<<" "<<bias<<" "<<noisy<<" "<<dropout<<" "<<drift<<" "<<truth<<" "<<est<<" "<<qpath<<" "<<sqrt(gx/n)<<" "<<sqrt(gy/n)<<" "<<sqrt(max(0.,x2/n-pow(sx/n,2)))<<" "<<sqrt(max(0.,y2/n-pow(sy/n,2)))<<endl;
  }
};
