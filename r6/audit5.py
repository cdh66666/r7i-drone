from compare5 import *
v=list(variant(2))
variants=[variant(0),variant(1),v,v[:15]+[3]+v[16:]]
for j,a in enumerate(variants):
    row=run((1115,1,a,nom,f'logs/audit{j}.csv' if j in (0,2) else None))[6]
    print(j,[round(z,4) for z in row],flush=True)
with open('logs/audit5.csv','w',newline='') as f:
    w=csv.writer(f)
    w.writerow('variant,seed,model,case,path,estimated_path,rmse,peak,tilt,clips,roll,pitch,hp_angle,hp_rate,hp_pos,end,estimated_end,false_center_s,lost'.split(','))
    for j,rows in enumerate(batch(variants,range(10100,10116))):
        for k,row in enumerate(rows):
            w.writerow([j,10100+k//36,k//18%2,k%18+1,*row])
        print(j,[round(st.median(r[i] for r in rows),3) for i in (0,2,3,9,13)],sum(r[0]<=50 and r[3]<5 for r in rows),flush=True)
