"""One-axis horizontal robustness check. State truth is available only to the plant."""
from coupled12_test import driver, values, sketch, root, code
import csv, itertools, subprocess, tempfile, statistics
from pathlib import Path

plant=driver.replace('  resetNavigation();', '''
  double level,bias,push;
  assert(scanf("%lf%lf%lf",&level,&bias,&push)==3);
  double excursion=0,high=0,filtered=0;
  resetNavigation();''').replace('roll=route?0:2','roll=0')
plant=plant.replace('1800*(x-previous)','1800*(x-previous+bias*(i?frame[(sample.seq)%4]*dt:0))')
plant=plant.replace('1,0,roll);','1,0,roll+level);').replace('target-roll)','target-roll-level)')
plant=plant.replace('v+=dt*(sum/mass','v+=dt*((i>=2000 && i<2500?push:0)+sum/mass')
plant=plant.replace('    x+=dt*v;', '''
    x+=dt*v;excursion=max(excursion,abs(x));
    filtered+=dt/(.04+dt)*(rate-filtered);
    high+=(rate-filtered)*(rate-filtered);''')
plant=plant[:plant.index('  printf("%.5f')]+'''
  printf("%.4f %.4f %.4f %.4f %.4f %.4f %.4f",excursion*1000,path*1000,
    sqrt(high/5000),err*1000,reverse*1000,peak,x*1000);
}
'''
def run():
    table=[]
    # Isolate the change to the horizontal loop. All other plant inputs match.
    with tempfile.TemporaryDirectory() as d:
        for label,src in [('nav3',code),('bench','#define R7I_HOST_RESIDUAL_TEST\n'+code)]:
            exe=Path(d)/'sim'
            subprocess.run(['g++','-std=c++17','-O2','-I',str(sketch),'-x','c++','-','-o',str(exe)],
                           input=src+plant,text=True,check=True)
            for case,(level,bias,push,route) in {
                'level':(0,0,0,0),'trim':(1.35,0,0,0),'trim_minus':(-1.35,0,0,0),
                'wind':(0,0,.18,0),'flow_bias':(0,.004,0,0),
                'brake':(0,0,0,1),'full':(0,0,0,2)}.items():
                for delay,seed in itertools.product((3,7,10),range(7810,7826)):
                    args=values+[delay,1,route,1,seed,level,bias,push]
                    p=subprocess.run([exe],input=' '.join(map(str,args)),text=True,capture_output=True,check=True)
                    table.append([label,case,delay*2,seed,*map(float,p.stdout.split())])
    out=Path(__file__).with_name('nav4-paired.csv')
    with out.open('w',newline='') as f:
        w=csv.writer(f,lineterminator='\n')
        w.writerow('version case delay_ms seed max_mm path_mm fast_rate_dps error_mm rebound_mm max_roll_deg final_mm'.split())
        w.writerows(table)
    for case in dict.fromkeys(x[1] for x in table):
        for version in ['nav3','bench']:
            subset=[x for x in table if x[:2]==[version,case]]
            print(case,version,len(subset),*[round(statistics.median(x[i] for x in subset),3) for i in range(4,10)])

if __name__=='__main__':run()
