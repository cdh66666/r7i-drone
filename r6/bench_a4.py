"""Run under Linux from r6. Only the four motor calibration constants are generated."""
import csv,json,subprocess,statistics as st,os,tempfile
from pathlib import Path
from concurrent.futures import ThreadPoolExecutor
tmp=tempfile.TemporaryDirectory()
folder=Path(tmp.name)
fit=json.loads(Path('logs/drive.json').read_text())
def arr(k):return ','.join(map(str,fit[k]))
(folder/'drive_fit.hpp').write_text(f"""
constexpr double hoverRPM={fit['hover_rpm']},lagSec={fit['tau_ms']/1000};
constexpr double gainRPM[4]={{{arr('rpm_per_unit')}}},offRPM[4]={{{arr('offset_rpm')}}};
""")
exe=folder/'a4'
subprocess.run(['g++','-std=c++17','-Wall','-O3','-I'+tmp.name,'a4.cpp','-o',exe],check=True)
candidate=[4.9,6.25,41,1.24,.84,.064,.017,13,.63,.48]
def job(v=None,seed=1115,m=1,route=0,c=0,lag=50,delay=7,disable=0,trace='-'):
    return [seed,m,route,c,int(bool(v)),lag,delay,disable,trace,*(v or [])]
def run(rows,roll=None):
    env=dict(os.environ)
    env.pop('ROLL4',None)
    if roll:env['ROLL4']=roll
    out=subprocess.check_output([exe],input=''.join(' '.join(map(str,r))+'\n' for r in rows),text=True,env=env)
    lines=[list(map(float,l.split())) for l in out.splitlines()]
    assert len(lines)==len(rows)
    return lines
def study(name,rows,roll=False):
    results=run(rows,'logs/roll_a4.bin') if roll else run(rows)
    with open('logs/a4_'+name+'.csv','w',newline='') as f:
        w=csv.writer(f,lineterminator='\n')
        w.writerow('seed model route case version lag_ms delay_ticks disabled path peak_error peak_roll hp_rate post_x peak_z rpm_step clips estimator_rms roll_proxy'.split())
        for r,z in zip(rows,results):w.writerow(r[:8]+z)
    for v in (0,1):
        group=[z for r,z in zip(rows,results) if r[4]==v]
        print(name,v,[round(st.median(a),3) for a in zip(*group)],'max hp',round(max(a[3] for a in group),2),'clips',sum(a[7] for a in group))
if __name__=='__main__':
    variants=(None,candidate)
    for route,name in enumerate(['hold','stop','snap']):
        run([job(v,route=route,trace=f'logs/a4_{name}{k}.csv') for k,v in enumerate(variants)])
        study(name,[job(v,s,m,route,c) for v in variants for s in range(14200,14216) for m in range(2) for c in range(6)],not route)
    study('stress',[job(v,s,m,0,c,l,d) for v in variants for l in [35,50,65] for d in [3,7,10] for s in [428,827] for m in range(2) for c in range(6)])
    study('isolate',[job(v,disable=a) for v in variants for a in range(4)])
