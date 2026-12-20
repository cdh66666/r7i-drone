"""Host-only return experiment. Reuse the R6 motor, IMU, flow and controller.
The return policy has only onboard estimates. The plant truth is for scoring.
No route from this experiment is sent to hardware.
"""
from coupled12_test import code, driver, sketch, values
from pathlib import Path
from statistics import median
from itertools import product
import tempfile,subprocess,csv

def change(source,a,b):
    assert source.count(a)==1,a
    return source.replace(a,b)

sim=change(driver,'  resetNavigation();',r'''
  double bias,level;
  assert(scanf("%lf%lf",&bias,&level)==2);
  int stable=0;
  double away=0,moveDuringWait=0;
  PilotLink12 link;
  resetNavigation();''')
sim=change(sim,'i<=5000','i<=9000')
sim=change(sim,'1800*(x-previous)','1800*(x-previous+bias*(i?frame[sample.seq%4]*dt:0))')
sim=change(sim,'1,0,roll);','1,0,roll+level);')
sim=change(sim,'target-roll)','target-roll-level)')
sim=sim[:sim.index('    float stick=0;')]+r'''
    // 1 s stationary, 2.5 s commanded travel, then a lost radio.
    constexpr int lost=1750, home=lost+PilotLink12::waitMs/2;
    const uint32_t age=i>lost?2u*(i-lost):0;
    if(i<=home)link.command(533,age,true,true,now,i<=lost?i:lost,false,true,false);
    float stick=i>=500?.14f/.72f*link.authority(age):0;
    if(i==lost)away=x;
    if(i>=lost && i<home)moveDuringWait=max(moveDuringWait,abs(x-away));
    // Counterfactual only. On actual nav5 this decision is LAND, not RETURN.
    if(i>=home){
      assert(link.landing && link.reason==1);
      const float v=std::clamp(-1.15f*posEstX,-.12f,.12f);
      stick=v/.72f;
      if(abs(posEstX)<.020f && abs(hVelX)<.040f)++stable;else stable=0;
    }
''' +sim[sim.index('    stkRollF='):]
sim=sim[:sim.index('    if(!seed &&')]+r'''
    if(seed==7810 && delay==7 && i%10==0)
      fprintf(stderr,"%d,%.3f,%.3f,%.3f,%.3f\n",i*2,x*1000,posEstX*1000,roll,v*1000);
    if(stable>=200 || i==9000){
      printf("%d,%d,%.3f,%.3f,%.3f,%.3f",stable>=200,i*2,away*1000,
        moveDuringWait*1000,x*1000,posEstX*1000);
      return 0;
    }
''' +sim[sim.index('    rate+=dt*'):]
sim=sim[:sim.index('  printf("%.5f')]+ '  return 1;\n}\n'

out=Path(__file__).parent
rows=[]
with tempfile.TemporaryDirectory() as d:
    exe=Path(d)/'return'
    subprocess.run(['g++','-std=c++17','-O2','-I',str(sketch),'-x','c++','-','-o',str(exe)],
                   input=code+sim,text=True,check=True)
    for name,bias,level in [('base',0,0),('bias4',.004,0),('bias-4',-.004,0),('trim',0,1.35)]:
        results=[]
        for delay,seed in product([3,7,10],range(7810,7826)):
            p=subprocess.run([exe],input=' '.join(map(str,values+[delay,1,3,1,seed,bias,level])),
                             text=True,capture_output=True,check=True)
            result=list(map(float,p.stdout.split(',')))
            rows.append([name,delay*2,seed,*result])
            if result[0]:results.append(abs(result[-2]))
            if p.stderr:
                (out/f'nav5-{name}.csv').write_text('ms,true_mm,estimate_mm,roll_deg,v_mm_s\n'+p.stderr)
        if results:
            print(name,'declared',len(results),'/48 median and max true error mm',median(results),max(results),
                  'under 5mm',sum(e<5 for e in results))
        else:print(name,'no arrival')
with (out/'nav5-return.csv').open('w',newline='') as f:
    w=csv.writer(f,lineterminator='\n')
    w.writerow('case delay_ms seed declared end_ms at_loss_mm wait_excursion_mm true_mm estimate_mm'.split())
    w.writerows(rows)
