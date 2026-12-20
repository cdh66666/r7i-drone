def origin_patch(patch):
    patch('#include "imu4.hpp"','#define ORIGIN5 1\n#include "reference5.hpp"\n#include "imu4.hpp"')
    patch('   assert(cin.good());','''   cin>>mode5>>fixGain>>velocityCorrection>>flowFraction;
   assert(cin.good());''')
    patch('    Fusion4 fx,fy;','''    Fusion4 fx,fy;
    mt19937 optical5(seedValue+94575);
    normal_distribution<double> tilt5(0,.07);
    double x0=0,y0=0,lastX=0,lastY=0,atX=0,atY=0;
    bool imageOk=false,originOk=false;
    int lost5=0;
    double terminal=0,estimated=0,wrong5=0;
''')
    patch('   if(version&256){','''   if(mode5>=2 && i%20==0){
     // Synthetic optical front end, 25 Hz. Include constant tilt error.
     auto image=Ground5::expose(X.x,Y.x,(X.a-bias)*rad3,(Y.a-.65*bias)*rad3,optical5);
     imageOk=Ground5::rectify(image,(rollF+tilt5(optical5))*rad3,(pitchF+tilt5(optical5))*rad3,atX,atY);
     if(mode5==3 && i>=3000 && i<4000)imageOk=false;
     if(!i && imageOk){x0=atX;y0=atY;originOk=true;}
     imageOk=imageOk && originOk;
     fx.memory.capture(fx.pos);fy.memory.capture(fy.pos);
   }
   if(mode5>=2 && i%20==19){
     if(imageOk){
       lastX=atX-x0;lastY=atY-y0;
       fx.memory.fix(fx.pos,fx.vel,fx.b,lastX,fixGain);
       fy.memory.fix(fy.pos,fy.vel,fy.b,lastY,fixGain);
     }else lost5++;
   }
   if(version&256){''')
    patch('   ox=posEstX;', '''   terminal=hypot(X.x,Y.x)*1000.;
   estimated=hypot(posEstX,posEstY)*1000.;
   wrong5+=(estimated<5 && terminal>=5)*.002;
   ox=posEstX;''')
    patch('<<sqrt((hp[4].power+hp[5].power)/7251)<<','''<<sqrt((hp[4].power+hp[5].power)/7251)<<" "<<terminal<<" "<<estimated<<" "<<wrong5<<" "<<lost5<<''')
    patch('%.6f,%d\\n",2*i','%.6f,%d,%.6f,%.6f,%d,%.6f,%.6f\\n",2*i')
    patch('int(fresh&&accepted));','int(fresh&&accepted),1000*lastX,1000*lastY,int(i%20==19&&imageOk),flowTrimR,flowTrimP);')
