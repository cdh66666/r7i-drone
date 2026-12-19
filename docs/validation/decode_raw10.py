"""Convert a frozen rc10 raw CSV into time-aligned engineering units. Keep raw input."""
import csv,sys
from pathlib import Path
def convert(src,dst):
    rows=csv.DictReader(x for x in src if not x.startswith('#'))
    names='imuUs flowUs rawAx rawAy rawAz rawGx rawGy rawGz rawStatus'.split()
    if not set(names).issubset(rows.fieldnames or []):
        raise ValueError('Missing six-axis channels. Legacy CSV cannot recover horizontal acceleration.')
    w=csv.writer(dst)
    w.writerow('flight,logTick,imuUs,dtUs,gap,ax_g,ay_g,az_g,gx_dps,gy_dps,gz_dps,flowSeq,freshFlow,flowAgeUs,dx,dy,fq'.split(','))
    last=None
    for row in rows:
        stamp,flow,*raw,status=[int(row[k]) for k in names]
        seq,tick,flight=[int(row[k]) for k in ('flowSeq','logTick','flight')]
        if not status&1 or any(not -32768<=x<=32767 for x in raw):raise ValueError('invalid IMU row')
        a=[-raw[0]/4096,raw[1]/4096,-raw[2]/4096]
        if status&2:a=[(a[0]-.02916667)/.99916667,a[1]+.03,a[2]-.12]
        gyro=[-raw[3]/64,raw[4]/64,-raw[5]/64]
        first=last is None or flight!=last[0]
        dt=None if first else (stamp-last[2])%2**32
        gap=first or tick!=last[1]+1 or not 0<dt<=4000
        fresh=bool(status&4) and not first and seq!=last[3]
        age=(stamp-flow+2**31)%2**32-2**31 if status&4 else None
        w.writerow([flight,tick,stamp,dt,int(gap),*a,*gyro,seq,int(fresh),age,*[row[k] for k in ('dx','dy','fq')]])
        last=(flight,tick,stamp,seq)
if __name__=='__main__':
    with Path(sys.argv[1]).open(encoding='utf-8-sig') as f:convert(f,sys.stdout)
