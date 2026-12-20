def couple(patch):
    patch('   fx.sync=fy.sync=', '''   if(getenv("A_ROUTE")){
     // Smooth velocity stick demand. Integrate the pilot reference, then hold.
     auto ramp=[](double t){return clamp(t/.5,0.,1.);};
     auto pulse=[&](double t){return ramp(t)-ramp(t-2.5);};
     double stick=.10*(pulse(i*dt3-2)-pulse(i*dt3-8));
     // Send velocity feedforward only in A. No preview of future stick.
     double preview=(version&8192)?.65*p4.kv/p4.kp*stick:0;
     fx.pos-=stick*dt3+preview;
     leadStick=preview;
     track+=stick*dt3;
   }
   fx.sync=fy.sync=''')
    patch('   posEstX=fx.pos;','   fx.pos+=leadStick;posEstX=fx.pos+track;')
    patch('#include "drive.hpp"','#define PLAN_A\n#include "drive.hpp"')
    patch('    Fusion4 fx,fy;', '''    Fusion4 fx,fy;
    mt19937 zr(seedValue+419);
    normal_distribution<double> zn;
    double zhat=500,vhat=0,iz=0,iv=0,peakZ=0,angles=0,track=0,leadStick=0;''')
    patch('   rx5[i%10]', '''   double tiltC=cos(rollF*rad3)*cos(pitchF*rad3);
   double az=body.az+70*zn(zr)+12;
   if(i){vhat+=dt3*az;zhat+=dt3*vhat;}
   if(i%20==0){
     double range=round(body.z/(cos((X.a-bias)*rad3)*cos((Y.a-.65*bias)*rad3))+4*zn(zr));
     double dz=range*tiltC-zhat;
     zhat+=.22*dz;vhat+=.60*dz;
   }
   iz=clamp(iz+(500-zhat)*1.11*dt3,-180.,180.);
   double ev=clamp(2.63*(500-zhat)+iz,-500.,500.)-vhat;
   iv=clamp(iv+.23*ev*dt3,-140.,180.);
   double slope=(gainRPM[0]+gainRPM[1]+gainRPM[2]+gainRPM[3])/(4*hoverRPM);
   double boost=(version&8192)?min(16.,(1/sqrt(max(.75,tiltC))-1)/slope):0;
   double u=round(clamp(640+.55*ev+iv-.0075*az+boost,460.,930.))-640;
   body.collective=pow(1+slope*u,2);
   peakZ=max(peakZ,abs(body.z-500));
   angles+=X.a*X.a+Y.a*Y.a;
   rx5[i%10]''')
    patch('       X.rem+=drift;', '''       altFiltMm=zhat;
       m.z=body.z;
       X.rem+=drift;''')
    patch('%.6f,%d\\n",2*i','%.6f,%d,%.6f,%.6f,%.6f,%.6f\\n",2*i')
    patch('int(fresh&&accepted));','int(fresh&&accepted),body.z,zhat,flowTrimR,flowTrimP);')
    patch('<<sqrt((hp[4].power+hp[5].power)/7251)<<','<<sqrt((hp[4].power+hp[5].power)/7251)<<" "<<peakZ<<" "<<sqrt(angles/7501)<<')
