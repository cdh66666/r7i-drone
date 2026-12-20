"""Compare the actual rc11 and rc12 horizontal code at fixed height and yaw.
First run with git history available. rc11 remains immutable at 5726548.
"""
import csv
import json
import subprocess
import tempfile
from pathlib import Path
from nav12_test import code, sketch, root

logs=root/'r6/logs'
fit=json.loads((logs/'drive.json').read_text())
old=subprocess.check_output(['git','show','5726548:firmware/r7i_flight_cam/r7i_flight_cam.ino'],
                            cwd=root,text=True)
def prior(begin,end):
    i=old.index(begin)
    return old[i:old.index(end,i)]
# No cross-run static filter state. Each case executes in its own process.
old_loop=prior('  static GyroWindow11 rates;', '  DIAG_STAGE(5);')
prefix=code[:code.index('  const uint32_t age169=')]
legacy=prefix+'''
  bool g_armed=true;
  int g_mode=1,M_IDLE=0,g_thr=thr;
  static float prevFxRaw=0,prevFyRaw=0,flowBiasVx=0,flowBiasVy=0,prevVRefX=0,prevVRefY=0;
  static uint32_t flowPrevMs=0,flowLastSeq=0;
  auto bbFlow=sample;
  #define portENTER_CRITICAL(arg)
  #define portEXIT_CRITICAL(arg)
  {
'''+old_loop+'''}
}
'''
driver=r'''
#include <algorithm>
using std::max;
using std::abs;
int main(){
  double hover,gain[4];int delay,irregular,route,rotation,seed;
  assert(scanf("%lf",&hover)==1);
  for(double& g:gain)assert(scanf("%lf",&g)==1);
  assert(scanf("%d%d%d%d%d",&delay,&irregular,&route,&rotation,&seed)==5);
  std::mt19937 rng(seed);
  std::normal_distribution<double> jitter(0,.55);
  constexpr double dt=.002,rad=3.141592653589793/180,mass=.1429,arm=.047;
  constexpr double inertia=.0779*.094*.094/12+.0779*.065/mass*.033*.033+.065*.0105*.0105/2;
  const double kt=mass*9.80665/(4*hover*hover);
  resetNavigation();altFiltMm=500;
  Pid pid;pid.reset(0);pid.kp=.4f;pid.ki=.22f;pid.kd=.0125f;
  Imu11 gyro;
  double roll=route?0:2,rate=0,x=0,v=0,previous=0,startRoll=roll,rem=0;
  double dev[4]={},queue[32][4]={},peak=0,late=0,path=0,post=0,err=0;
  double releaseX=0,forward=0,reverse=0,rateSq=0;
  // Synthetic 16,24,18,22 ms frames, with exactly 20 ms mean interval.
  const int frame[4]={8,12,9,11};
  int next=0;
  now=1000;
  for(int i=0;i<=5000;i++,now+=2){
    gyro.step(0,rate+(seed?jitter(rng):0),dt);
    if(i==next){
      double turn=rotation==1?.242*(roll-startRoll)/.020:.242*rate;
      double pixels=1800*(x-previous)-turn+rem;
      int count=round(pixels);rem=pixels-count;
      if(seed)count+=round(jitter(rng));
      sample={now*1000,sample.seq+1,now,(int16_t)count,0,130,true};
      next+=irregular?frame[sample.seq%4]:10;
      previous=x;startRoll=roll;
    }
    float stick=0;
    if(route==1 && i>=500 && i<1500)stick=.1f/.72f;
    if(route==2){
      float t=(i-i%28)*dt;
      stick=std::clamp(std::min((t-1)*4.5f,1-(t-3)*9.f),0.f,1.f);
    }
    stkRollF=lpfStep(stkRollF,stick,dt,7.5f);
    tick(gyro.g,0,1,0,roll);
    double target=flowTrimR+(1-blend169(posConf))*stkRollF*6.5f;
    float u=pid.step(constrain(5.5*(target-roll),-250,250),gyro.g,dt,150,30);
    int o[4];mixOutput(640,u,0,0,o);
    double delivered=(o[0]-o[1]+o[2]-o[3])*.25;
    pid.it=constrain(pid.it+2.5f*(delivered-u)*dt,-150,150)*expf(-dt*.02f);
    double torque=0,sum=0;
    for(int j=0;j<4;j++){
      queue[i%32][j]=gain[j]*(o[j]-640);
      dev[j]+=(1-exp(-dt/.050))*(queue[(i+32-delay)%32][j]-dev[j]);
      double thrust=kt*pow(hover+dev[j],2);
      torque+=(j%2?-1:1)*arm*thrust;sum+=thrust;
    }
    peak=max(peak,abs(roll));
    err=max(err,abs(x-posEstX));
    if(i>4000)late+=roll*roll;
    if(i>0)path+=abs(v)*dt;
    if(i==1500)releaseX=x;
    if(i>1500 && i<=2250){
      post+=abs(v)*dt;
      forward=max(forward,x-releaseX);
      reverse=max(reverse,forward-(x-releaseX));
      rateSq+=rate*rate;
    }
    if(!isfinite(x+roll+posEstX))return 4;
    if(peak>10)return 3;
    if(!seed && delay==7 && irregular && rotation && i%10==0)
      fprintf(stderr,"%d,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f\n",
              2*i,x*1000,posEstX*1000,v*1000,roll,target,rate,path*1000,posRefX*1000);
    rate+=dt*torque/inertia/rad;
    roll+=dt*rate;
    v+=dt*(sum/mass*sin(rad*roll)-.25*v);
    x+=dt*v;
  }
  printf("%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f",peak,sqrt(late/1000),path*1000,err*1000,post*1000,forward*1000,reverse*1000,sqrt(rateSq/750));
}
'''
values=[fit['hover_rpm'],*fit['rpm_per_unit']]
def simulate(exe,config,seed):
    p=subprocess.run([exe],input=' '.join(map(str,values+config+[seed])),text=True,capture_output=True)
    assert p.returncode in (0,3),p.stderr[-500:]
    if config[0]<=10:assert not p.returncode
    metrics=['']*8 if p.returncode else p.stdout.split(',')
    return [revision,config[0]*2,*config[1:],p.returncode,*metrics],p.stderr

if __name__=='__main__':
  with tempfile.TemporaryDirectory() as d:
    result=[]
    noisy=[]
    for revision,source in [(11,legacy),(12,code)]:
        exe=Path(d)/'run'
        subprocess.run(['g++','-std=c++17','-O2','-I',str(sketch),'-x','c++','-','-o',str(exe)],
                       input=source+driver,text=True,check=True)
        for delay in [3,7,10,14,20]:
            for irregular in [0,1]:
                for route in [0,1,2]:
                    for rotation in [0,1]:
                        config=[delay,irregular,route,rotation]
                        row,log=simulate(exe,config,0)
                        if delay==7 and irregular and rotation:
                            assert len(log.splitlines())==501
                            trace=logs/f'rc{revision}_route{route}.csv'
                            trace.write_text('ms,x,estimated,v,roll,target,rate,path,hold_point\n'+log)
                        result.append(row)
                        if delay<=10 and irregular:
                            for seed in range(7810,7826):
                                noisy.append(simulate(exe,config,seed)[0]+[seed])
    columns='rc delay_ms jitter moving integrated_rotation aborted peak_deg last2s_deg path_mm worst_est_mm after_3s_mm forward_mm reverse_mm post_rate_dps'.split()
    with (logs/'coupled12.csv').open('w',newline='') as f:
        w=csv.writer(f,lineterminator='\n')
        w.writerow(columns)
        w.writerows(result)
    with (logs/'coupled12_noise.csv').open('w',newline='') as f:
        w=csv.writer(f,lineterminator='\n')
        w.writerow(columns+['seed'])
        w.writerows(noisy)
    from statistics import median
    for dataset in [result,noisy]:
        for r in range(3):
            pairs=[[a for a in dataset if a[0]==rev and a[3]==r and a[1]<=20] for rev in [11,12]]
            assert len(pairs[0])==len(pairs[1])>0
            print(len(pairs[0]),r,[[round(median(float(a[k]) for a in group),3) for k in range(6,14)] for group in pairs])
