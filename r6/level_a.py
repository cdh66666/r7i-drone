import os
os.environ.pop('A_ROUTE',None)
from plan_a import *
old=candidate(.82,.03,8,.12,.65)
def level(inner=8,damp=.12,rate=.65,kp=3.5,kv=2.3,ff=.92,lead=.06,filt=.024,trim=.09,fast=.5,drive=.053,brake=.8,follow=.9):
    return (14105+32768,drive,.45,1,kp,kv,inner,damp,ff,lead,filt,.09,.35,rate,1200,trim,fast,brake,follow)
if __name__=='__main__':
    vs=[old]+[level(trim=t,fast=f) for t in (.05,.13,.25) for f in (.2,.5,.8)]
    for i,rows in enumerate(batch(vs,[212,303])):
        print(i,[round(st.median(r[k] for r in rows),3) for k in (0,3,9,12,13)])
