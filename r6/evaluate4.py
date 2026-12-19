from fusion_run import *
p=json.loads(Path('logs/params4.json').read_text())
variants=[cfg(p,25),cfg(p),cfg(p,281,2)]
for j,flag in enumerate((57,313)):
    run((1115,1,cfg(p,flag),nom,'logs/null_force%d.csv'%j))
with open('logs/imu_pairs.csv','w',newline='') as f:
    w=csv.writer(f)
    w.writerow('version,seed,model,case,path,observer,error,peak,tilt,clips,roll,pitch,hp5_deg,hp10_dps,hp5_mm'.split(','))
    for j,v in enumerate(variants):
        if j<2:print(run((1115,1,v,nom,'logs/imu%d.csv'%(3+j)))[6])
        seeds=range(8300,8396)
        rows=batch([v],seeds)[0]
        for i,r in enumerate(rows):w.writerow([j,8300+i//36,i//18%2,i%18+1,*r])
        for m in (0,1):show([r for i,r in enumerate(rows) if i//18%2==m])
