"""Run matched nav5/nav6 closed-loop trials. Only the evaluator sees ground truth."""
from drift12_test import values,plant,sketch,root,code
from pathlib import Path
import subprocess,tempfile,itertools,statistics,csv
folder=Path(__file__).parent
src=subprocess.check_output(['git','show','209c8a7:firmware/r7i_flight_cam/r7i_flight_cam.ino'],cwd=root,text=True)
a='  const uint32_t age169='
prior=code[:code.index(a)]+src[src.index(a):src.index('  DIAG_STAGE(5);',src.index(a))]+code[code.index('  assert(isfinite(flowTrimR'):]
assert 'station.step(' not in prior and 'station.step(' in code
cases={'level':(0,0,0,0),'trim':(1.35,0,0,0),'trim_minus':(-1.35,0,0,0),
       'wind':(0,0,.18,0),'bias':(0,.004,0,0),'brake':(0,0,0,1),'full':(0,0,0,2),
       'combined':(.8,-.002,-.12,0)}
driver=plant.replace('if(!seed && delay==7 && irregular && rotation && i%10==0)',
                     'if(seed==9700 && delay==7 && i%10==0)')
driver=driver.replace('    if(i>0)path+=abs(v)*dt;', '''    if(i>0)path+=abs(v)*dt;
    if(i>0)maxStep=max(maxStep,abs(target-lastAngle));
    lastAngle=target;''').replace('double excursion=0','double lastAngle=0,maxStep=0,excursion=0')
driver=driver.replace('%.4f",excursion','%.4f %.4f",excursion').replace('peak,x*1000);','peak,x*1000,maxStep);')
def run():
    results=[]
    with tempfile.TemporaryDirectory() as d:
        for label,source in [('nav5',prior),('nav6',code)]:
            exe=Path(d)/label
            subprocess.run(['g++','-std=c++17','-O2','-I',str(sketch),'-x','c++','-','-o',str(exe)],
                           input=source+driver,text=True,check=True)
            for case,(level,bias,push,route) in cases.items():
                rows=[]
                for delay,seed in itertools.product((3,7,10),range(9700,9732)):
                    args=values+[delay,1,route,1,seed,level,bias,push]
                    p=subprocess.run([exe],input=' '.join(map(str,args)),text=True,capture_output=True,check=True)
                    row=list(map(float,p.stdout.split()))
                    assert len(row)==8
                    rows.append(row)
                    results.append([label,case,delay*2,seed,*row])
                    if p.stderr and case in ('level','trim','wind'):
                        (folder/f'hover6-{label}-{case}.csv').write_bytes(
                            ('ms,x_mm,estimate_mm,v_mm_s,roll,request,rate,path_mm,ref_mm\n'+p.stderr).encode())
                print(label,case,*[round(statistics.median(x),3) for x in zip(*rows)],
                      'joint',sum(r[0]<5 and r[1]<=50 for r in rows))
    with (folder/'hover6-paired.csv').open('w',newline='') as f:
        w=csv.writer(f,lineterminator='\n')
        w.writerow('version case delay_ms seed max_mm path_mm fast_rate_dps error_mm rebound_mm max_roll_deg final_mm request_step_deg'.split())
        w.writerows(results)
if __name__=='__main__':run()
