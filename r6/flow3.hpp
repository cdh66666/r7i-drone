#pragma once
// Causal per-axis rotation discrimination. The state contains no plant data.
struct Optical3{
  bool rawRotation=false;
  double evidence=0;
  Rotation5 hist;
  double previous[2]={},power[2]={.002,.002},clock=0,integral=0,old=0,weight=.5;
  bool primed=false;
  double correct(double gyro,double tilt,bool fresh,double count,double h,double quality,double scale){
    hist.push(gyro);clock+=dt3;integral+=dt3*9.81*sin(tilt*rad3);
    if(!fresh)return count;
    double out=count;
    if(clock>=.008 && clock<=.04 && quality>=25 && h>.12){
      double k=.15+.046/h, inst=k*gyro, exposure=k*scale*hist.mean();
      double v[2]={(count+inst)*h/(900*clock),(count+exposure)*h/(900*clock)};
      for(int j=0;j<2;j++){
        double residual=v[j]-previous[j]-.5*(old+integral);
        if(primed)power[j]+=.065*(min(.025,residual*residual)-power[j]);
        previous[j]=v[j];
      }
      // Use the preceding frames' evidence when correcting the current count.
      if(rawRotation){
        evidence=clamp(.995*evidence+log((power[0]+.00015)/(power[1]+.00015)),-20.,20.);
        out+=(exposure-inst)/(1+exp(-evidence));
      }else out+=weight*(exposure-inst);
      weight=1/(1+pow((power[1]+.00015)/(power[0]+.00015),5));
      old=integral;primed=true;
    }else primed=false;
    clock=integral=0;return out;
  }
};
