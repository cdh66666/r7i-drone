from pathlib import Path
import json,subprocess
root=Path(__file__).parent
src=(root/'firmware/r7i_flight_cam/r7i_flight_cam.ino').read_text('utf8')
rows=[json.loads(l) for l in (root/'fixtures/imu-vectors.jsonl').read_text('utf8').splitlines()]
assert len(rows)==36
# These are corrected body rates, used only as fault magnitudes, not raw samples.
data=',\n'.join('{'+','.join(str(r[k]) for k in ('gr','gp','gy'))+'}' for r in rows)
cpp=r'''
#include <cmath>
#include <cassert>
#include <cstdint>
#include <cstdio>
using namespace std;
uint32_t t=0,g_zeroMs=0;
float gb[3]={};
bool g_armed=false;
int g_mode=0,M_IDLE=0,n=0,test=0;
uint32_t millis(){return t;}
void delay(int ms){t+=ms;}
float faults[][3]={DATA};
bool imuRead(float*a,float*g){
  n++;
  a[0]=a[1]=0;a[2]=1.01;
  g[0]=.2;g[1]=-.3;g[2]=3.4;
  if(test==1 && n==220)g[0]=3;
  if(test==2 && n>190)a[0]=.09;
  if(test==3 && n==104)return false;
  if(test==4)g[1]=NAN;
  if(test==5)a[2]=0;
  if(test==6)g[0]=-23.7;
  if(test>=7)for(int i=0;i<3;i++)g[i]=faults[test-7][i];
  return true;
}
'''.replace('DATA',data)+src[src.index('static bool calibBias('):src.index('static volatile uint32_t lastUnsteadyMs')]+r'''
int main(){
 assert(calibBias(1000,250));
 assert(fabs(gb[2]-3.4)<.001);
 float prev[3]={gb[0],gb[1],gb[2]};
 auto stamp=g_zeroMs;
 for(test=1;test<43;test++){
   n=0;assert(!calibBias(1000,250));
   for(int i=0;i<3;i++)assert(gb[i]==prev[i]);
   assert(g_zeroMs==stamp);
 }
 puts("PASS stable, 6 fault cases, 36 telemetry-derived fault vectors, fail preserves bias");
}
'''
subprocess.run(['wsl.exe','-d','Ubuntu-22.04','-e','bash','-c',
    '''set -eu; d=$(mktemp -d); trap 'rm -f "$d/check"; rmdir "$d"' EXIT; g++ -std=c++17 -x c++ - -o "$d/check"; "$d/check"'''],input=cpp.encode(),check=True)
