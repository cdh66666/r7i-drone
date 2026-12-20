"""Single-axis bench. Exercise the actual firmware PID, derivative filter and mixer.
Use centered rotor perturbations, holding constant equilibrium torque at trim.
"""
from pathlib import Path
import csv, json, subprocess, tempfile

root=Path(__file__).resolve().parents[2]
sketch=root/'firmware/r7i_flight_cam'
logs=root/'r6/logs'
s=(sketch/'r7i_flight_cam.ino').read_text()
def block(begin,end):
    i=s.index(begin)
    return s[i:s.index(end,i)]
fit=json.loads((logs/'drive.json').read_text())
code=r'''
#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstdio>
#include <random>
#include "sensor11.h"
using namespace std;
#define constrain(x,a,b) fminf(b,fmaxf(a,x))
constexpr float PI_F=3.14159265f;
struct {float angP,rp,ri,rd,pp,pi,pd,yp,mang,trMax,trimR,trimP;
        int idle,mthr,sgR,sgP,sgY;} P;
float g_rot;
''' +block('static void paramsDefault','static void paramsSave')+block('static void mixOutput','// ----')+block('struct Pid {','\n};')+r'''
};
''' +block('static const float IMAX','\n')+'\n'+block('static const float DFC','\n')+r'''
int main(){
  double hover,gain[4];
  assert(scanf("%lf",&hover)==1);
  for(double& g:gain)assert(scanf("%lf",&g)==1);
  paramsDefault();
  constexpr float dt=.002f;
  const double mass=.1429,arm=.047,cell=.065;
  const double inertia=.0779*.094*.094/12+.0779*cell/mass*.033*.033+cell*.0105*.0105/2;
  const double kt=mass*9.80665/(4*hover*hover);
  for(int lag:{35,50,65})for(int delay:{3,7,10,14,20,27})
  for(int mode:{0,1})for(int quant:{0,1,2})for(int noisy:{0,1}){
    // Starting at rest, release from a 2 degree bank, no further excitation.
    double roll=2,rate=0,dev[4]={},queue[32][4]={};
    double early=0,late=0,peak=0,rate2=0;
    int changes=0,old=0,stop=0;
    double residual=0;
    mt19937 rng(1115);
    normal_distribution<double> vibration(0,.55);
    double step2=0;
    Pid pid;pid.reset(0);pid.kp=P.rp;pid.ki=P.ri;pid.kd=P.rd;
    Imu11 gyro;
    for(int i=0;i<3000;i++){
      float input=rate+noisy*vibration(rng);
      gyro.step(0,input,dt);
      float g=mode?gyro.g:input;
      float sp=constrain(-P.angP*roll,-P.trMax,P.trMax);
      float u=pid.step(sp,g,dt,IMAX,DFC);
      int o[4];mixOutput(640,u+residual,0,0,o);
      double delivered=quant?(o[0]-o[1]+o[2]-o[3])*.25:u;
      if(quant==2)residual=clamp(residual+u-delivered,-.5,.5);
      pid.it=constrain(pid.it+2.5f*(delivered-u)*dt,-IMAX,IMAX)*expf(-dt*.02f);
      double torque=0;
      for(int j=0;j<4;j++){
        int sign=j%2?-1:1;
        queue[i%32][j]=gain[j]*(quant?o[j]-640:sign*u);
        dev[j]+=(1-exp(-dt*1000/lag))*(queue[(i+32-delay)%32][j]-dev[j]);
        torque+=sign*kt*arm*pow(hover+dev[j],2);
      }
      rate+=dt*torque/inertia*180/PI_F;
      roll+=dt*rate;
      if(i<500)early+=roll*roll;
      if(i>=2000){
        late+=roll*roll;rate2+=rate*rate;
        if(quant && old!=o[0])changes++;
        step2+=pow(o[0]-old,2);
      }
      peak=max(peak,abs(roll));old=o[0];
      assert(isfinite(roll));
      if(peak>10){stop=i+1;break;} // stop outside the small-angle regime
    }
    printf("%d,%d,%d,%d,%d,%.8f,%.8f,%.8f,%.8f,%d,%d,%.8f\n",
           lag,delay*2,mode,quant,noisy,stop?NAN:sqrt(early/500),stop?NAN:sqrt(late/1000),
           stop?NAN:sqrt(rate2/1000),peak,stop||!quant?-1:changes,stop*2,
           stop||!quant?NAN:sqrt(step2/1000));
  }
}'''
with tempfile.TemporaryDirectory() as tmp:
    exe=Path(tmp)/'inner'
    subprocess.run(['g++','-std=c++17','-O2','-I',str(sketch),'-x','c++','-','-o',str(exe)],input=code,text=True,check=True)
    values=[fit['hover_rpm'],*fit['rpm_per_unit']]
    out=subprocess.check_output([exe],input=' '.join(map(str,values)),text=True)
rows=[list(map(float,r)) for r in csv.reader(out.splitlines())]
assert len(rows)==216
for row in rows:
    if row[:3]==[50,14,1] or row[0]==50 and row[2:5]==[1,1,0]:
        print(row)
    if row[1]<=20:
        assert row[10]==0 and row[6]<row[5]
with (logs/'inner12.csv').open('w',newline='') as f:
    f.write('lag_ms,delay_ms,gyro11,quantization,noisy,first_s_deg,last_2s_deg,last_2s_dps,peak_deg,m1_changes_last_2s,aborted_ms,m1_step_rms\n')
    f.write(out)
