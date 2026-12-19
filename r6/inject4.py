def extend(patch):
    patch('int version,delaySteps;', '''#include "imu4.hpp"
int version,delaySteps;
double noise4;
''')
    patch(' Optical3 flowR,flowP;', ''' Optical3 flowR,flowP;
    Accelerometer imuX,imuY;
    Fusion4 fx,fy;
    mt19937 rng4(seedValue+51291);
    normal_distribution<double> init(0,.025);
    imuX.bias=init(rng4)*noise4;imuY.bias=init(rng4)*noise4;
    HP4 hp[6];
    double extErr=0;
''')
    patch('   flowTrimR=east.tick','''   double ax4=imuX.sense(X.v,rollF,bias,rng4,noise4);
   double ay4=imuY.sense(Y.v,pitchF,.65*bias,rng4,noise4);
   if(version&256){
     flowTrimR=fx.tick(rollF,g_gr,ax4,fresh,flowX,.001*altFiltMm,flowQuality);
     flowTrimP=fy.tick(pitchF,g_gp,ay4,fresh,flowY,.001*altFiltMm,flowQuality);
     posEstX=fx.pos;posEstY=fy.pos;
   }else{
   flowTrimR=east.tick''')
    patch('posEstY=north.position;', '''posEstY=north.position;
   }
   hp[0].step(X.a,5,i);hp[1].step(Y.a,5,i);
   hp[2].step(X.g,10,i);hp[3].step(Y.g,10,i);
   hp[4].step(X.x*1000,5,i);hp[5].step(Y.x*1000,5,i);''')
    patch('cin>>version>>massG>>side>>motorScale>>delaySteps>>lead>>lim;','''cin>>version>>massG>>side>>motorScale>>delaySteps>>lead>>lim>>noise4;
   cin>>p4.kp>>p4.kv>>p4.inner>>p4.damp>>p4.ff>>p4.lead>>p4.filter>>p4.vg>>p4.bg>>p4.rate>>p4.slew;
   assert(cin.good());''')
    patch('<<sqrt(metrics.gy/metrics.n)<<','''<<sqrt(metrics.gy/metrics.n)<<" "<<sqrt((hp[0].power+hp[1].power)/7251)<<" "<<sqrt((hp[2].power+hp[3].power)/7251)<<" "<<sqrt((hp[4].power+hp[5].power)/7251)<<''')
    patch('%.3f,%.3f,%.3f,%.3f\\n",','%.3f,%.3f,%.3f,%.3f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f\\n",')
    patch('body.rpm[3]);','body.rpm[3],ax4,ay4,fx.f,fy.f,g_gr,g_gp);')
