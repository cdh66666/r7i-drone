def extend11(patch):
    patch(' Optical3 flowR,flowP;', ''' Optical3 flowR,flowP;
    flowR.rawRotation=flowP.rawRotation=(version&4096);''')
    for name,raw,filtered in [('flowR','gx11','g_gr'),('flowP','gy11','g_gp')]:
        patch(name+'.correct('+filtered+',',name+'.correct((version&4096)?'+raw+':'+filtered+',')
    patch('#include "imu4.hpp"','#include "imu4.hpp"\n#include "../firmware/r7i_flight_cam/sensor11.h"')
    patch('    Fusion4 fx,fy;', '''    Fusion4 fx,fy;
    Imu11 ix,iy;Flow11 smooth11x,smooth11y,px11,py11;
    mt19937 vib(seedValue+639);
    normal_distribution<double> jitter(0,.55);
    double rawU=0,rawV=0,outU=0,outV=0,time11=0;bool accepted=false;''')
    patch('   if(version&1){','''   double ax4=imuX.sense(X.v,rollF,bias,rng4,noise4);
   double ay4=imuY.sense(Y.v,pitchF,.65*bias,rng4,noise4);
   double gx11=X.g+jitter(vib),gy11=Y.g+jitter(vib);
   ix.step(ax4,gx11,dt);iy.step(ay4,gy11,dt);
   g_gr=(version&512)?ix.g:gx11;g_gp=(version&512)?iy.g:gy11;
   if(version&1){''')
    patch('   double ax4=imuX.sense(X.v,rollF,bias,rng4,noise4);\n   double ay4=imuY.sense(Y.v,pitchF,.65*bias,rng4,noise4);\n   if(version&256){','''   time11+=dt;
   if(fresh){
     accepted=time11>=.008 && time11<=.04 && flowQuality>=25;
     if(accepted){
       double h=.001*altFiltMm,k=.15+.046/h;
       double R=g_gr,P=g_gp;
       rawU=(flowX+k*R)*h/(900*time11);
       rawV=(flowY+k*P)*h/(900*time11);
       outU=smooth11x.step(rawU,time11);outV=smooth11y.step(rawV,time11);
       if(version&1024){
         double du=0,dv=0;
         if(version&2048){
           du=fx.vel-px11.step(fx.vel,time11);
           dv=fy.vel-py11.step(fy.vel,time11);
         }
         flowX=(outU+du)*900*time11/h-k*R;
         flowY=(outV+dv)*900*time11/h-k*P;
       }
     }else {smooth11x={};smooth11y={};px11={};py11={};}
     time11=0;
   }
   if(version&256){''')
    patch('   time11+=dt;', '''   if(fresh && (version&4096)){
      double k=.15+.046/(.001*altFiltMm);
      flowX+=k*(gx11-g_gr);flowY+=k*(gy11-g_gp);
   }
   fx.sync=fy.sync=(version&8192);
   time11+=dt;''')
    patch('rollF,g_gr,ax4,fresh','rollF,g_gr,(version&512)?ix.a:ax4,fresh')
    patch('pitchF,g_gp,ay4,fresh','pitchF,g_gp,(version&512)?iy.a:ay4,fresh')
    patch('%.6f,%.6f\\n",2*i','%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%d\\n",2*i')
    patch('fx.f,fy.f,g_gr,g_gp);','fx.f,fy.f,X.g,Y.g,gx11,gy11,ix.g,iy.g,ix.a,iy.a,rawU,rawV,outU,outV,int(fresh&&accepted));')
    patch('body.step(X,Y,flowTrimR,flowTrimP,bias,tau,w3);','body.step(X,Y,flowTrimR,flowTrimP,bias,tau,w3,g_gr,g_gp);')
if __name__=='__main__':
    import os
    os.environ['R6_SENSOR11']='1'
    from fusion_run import *
    p=json.loads(Path('logs/params4.json').read_text())
    for i,flag in enumerate((281,793,1817)):
        print(flag,run((1115,1,cfg(p,flag),nom,'logs/filter%d.csv'%i))[6])
        show(batch([cfg(p,flag)],range(8510,8516))[0])
