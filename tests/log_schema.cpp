// Host-only test of the same black-box serializer as the board.
#include "../firmware/r7i_espidf/src/flight_log.h"
#include <string.h>
int main(){
  BbSample s{};
  s.ms=4199;s.dtUs=1116;s.execUs=653;s.vbMv=3723;s.quality=140;
  s.mode=1;s.armed=1;s.eff=510;s.altMm=447;s.flowSeq=210;s.tofSeq=150;
  s.boot=180302;s.seq=4;s.gx=-1234;s.gy=4321;s.az=1002;s.trust=92;
  s.motor[0]=505;s.motor[1]=521;s.motor[2]=498;s.motor[3]=516;
  s.imuAge=0;s.flowAge=5;s.tofAge=12;s.rangeMm=449;s.altCm=45;
  char block[384];
  if(formatSample(block,8,s)!=-1)return 1;
  int n=formatSample(block,sizeof(block),s);
  if(n<=0||n!=(int)strlen(block))return 2;
  fputs(BB_CSV,stdout);
  fputs(block,stdout);
  return 0;
}
