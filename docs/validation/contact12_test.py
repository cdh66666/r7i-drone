"""Offline regression of the aircraft's landing detector and takeoff range gate."""
from pathlib import Path
import subprocess, tempfile, sys
from nav12_test import sketch, block

source = r'''
#include <cassert>
#include <cstdio>
#include "contact10.h"
#include "navigation12.h"
bool hasRanger=true,g_altHold=true;
uint32_t tofAt=1000,tofSeq=1;
uint8_t tofStatus=0;
int tofMm=26;
Range12 readRange(){return {tofMm,tofStatus,tofAt,tofSeq};}
''' + block('static int rangeValue(', 'static void initMeasurements(') + r'''
int main(){
  assert(takeoffRangeReady(1100));
  assert(!takeoffRangeReady(1101));
  assert(rangeValue(1249)==26 && rangeValue(1250)==-1);
  assert(rangeValue(999)==-1);
  for(int raw:{0,14,1301,65535}){
    Range12 frame{raw,0,1000,55};
    assert(frame.mm==raw && frame.value(1020)==-1 && !frame.groundReady(1020));
  }
  for(int mm:{-1,0,14,15,26,89,90,500,1301}){
    tofMm=mm;
    assert(takeoffRangeReady(1050)==(mm>=15 && mm<90));
  }
  tofMm=25;tofStatus=1;assert(!takeoffRangeReady(1050));
  tofStatus=0;tofSeq=0;assert(!takeoffRangeReady(1050));
  tofSeq=2;hasRanger=false;assert(!takeoffRangeReady(1050));
  hasRanger=true;tofAt=0xfffffff0u;assert(takeoffRangeReady(20));
  for(int test=0;test<8;test++){
    Contact10 c;
    if(test!=0)c.step(true,false,0,1,480,485);
    for(int i=0;i<=1000;i+=2){
      bool latch=c.step(true,test!=1,i,test==2?2:2+i/35,
        test==3?100:test==4?-1:test==5?((i%100)<50?19:50):24,test==6?250:6);
      if(test!=7 || i<145)assert(!latch);
      else if(i>=180)assert(latch);
    }
    assert(!c.step(false,true,1200,123,20,0));
    assert(!c.flew&&!c.locked);
  }
  int id,time,seq,range,height,land,prior=-1;
  Contact10 c;
  while(scanf("%d%d%d%d%d%d",&id,&time,&seq,&range,&height,&land)==6){
    if(prior!=id)c=Contact10{};
    prior=id;
    if(!c.locked && c.step(true,land,time,seq,range,height)){
      assert(land && range>0 && range<=35 && height<=35);
      printf("%d %d %d %d\n",id,time,range,height);
    }
  }
}
'''
with tempfile.TemporaryDirectory() as d:
    exe=Path(d)/'contact'
    subprocess.run(['g++','-std=c++17','-O2','-I',str(sketch),'-include','initializer_list',
                    '-x','c++','-','-o',str(exe)],input=source,text=True,check=True)
    data=Path(sys.argv[1]).read_bytes() if len(sys.argv)>1 else b''
    replay=subprocess.check_output([exe],input=data).decode()
    if data:
        first=list(map(int,replay.splitlines()[0].split()))
        assert first[0]==0 and 64170<first[1]<65000
        print(replay)
    print("PASS range readiness, wraparound and 8 landing scenarios")
