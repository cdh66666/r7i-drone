"""Exercise real C++ stick handling and flow readiness without a network."""
from nav12_test import block,sketch
import csv,tempfile,subprocess
from pathlib import Path

src=r'''
#include <cassert>
#include <cstdio>
#include "navigation12.h"
bool g_armed=true,stopPending=false,hasFlow=true;
int g_mode=1,M_FLY=1,g_thr=0;
float g_stkRoll=0,g_stkPitch=0,g_stkYaw=0;
uint32_t lease=1,now=1000,g_lastStick=1000,lastSeq=0,flowSampleMs=0;
uint32_t millis(){return now;}
''' + block('static bool applyStick(', 'static void handleStick()') + block(
    'static volatile float flowEvidence','static volatile uint32_t flowSeq')+r'''
int main(){
  PilotLink12 link;
  assert(applyStick(1,1,1000,0,0,0,0));
  now+=50;
  assert(applyStick(1,2,now,533,0,-.36f,1));
  now+=400;
  assert(applyStick(1,2,1050,533,0,-.36f,1) && g_lastStick==1050);
  assert(!applyStick(1,2,1050,533,0,0,0));
  now=1050+1584;
  assert(!applyStick(1,3,1050,533,0,-.36f,1) && g_lastStick==1050);
  assert(applyStick(1,3,now,533,0,0,0));
  assert(link.authority(120)==1 && link.authority(210)==.5f && link.authority(300)==0);
  assert(link.authority(1584)==0 && link.command(533,1584,true,true)==533);
  assert(link.command(533,2499,true,true)==533);
  assert(link.command(533,2500,true,true)==380);
  assert(link.command(533,0,true,true)==380 && link.authority(0)==0);
  assert(link.command(0,0,true,true)==0);
  bool old=false,current=false;
  int oldFlips=0,flips=0,valid=0,frames=0;
  unsigned stamp;int q;
  while(scanf("%u%d",&stamp,&q)==2){
    now=stamp;observeFlow(now,q);++frames;
    bool before=q>=25 && flowEvidence>=.5f;
    bool after=flowVerified();
    oldFlips+=before!=old;flips+=after!=current;valid+=after;
    old=before;current=after;
  }
  printf("Actual pre-throttle frames=%d UI gate transitions before=%d after=%d eligible=%d\n",frames,oldFlips,flips,valid);
  assert(frames>50 && valid>0 && flips<oldFlips);
  for(int i=0;i<30;++i){now+=20;observeFlow(now,100);}
  assert(flowVerified());
  now+=20;observeFlow(now,12);assert(flowVerified());
  now+=20;observeFlow(now,10);now+=6;assert(!flowVerified());
  for(int i=0;i<30;++i){now+=20;observeFlow(now,100);}
  now+=41;assert(!flowVerified());
  now+=2;observeFlow(now,100);assert(!flowVerified());
  for(int i=0;i<40;++i){now+=20;observeFlow(now,20);}
  assert(!flowVerified());
  puts("PASS single weak frame, persistent degradation, stale data, duplicate, clock resync and latched landing");
}
'''
frames={}
with Path(__file__).with_name('rc12-nav3-flight.csv').open() as f:
    next(f)
    for row in csv.DictReader(f):
        if int(row['cmd']):break
        frames[row['flowSeq']]=(int(row['flowUs'])//1000,int(row['fq']))
with tempfile.TemporaryDirectory() as d:
    exe=Path(d)/'link'
    subprocess.run(['g++','-std=c++17','-O2','-I',str(sketch),'-x','c++','-','-o',str(exe)],
                   input=src,text=True,check=True)
    subprocess.run([exe],input=''.join(f'{t} {q}\n' for t,q in frames.values()),text=True,check=True)
