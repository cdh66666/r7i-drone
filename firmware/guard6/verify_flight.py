"""Offline, compile the actual production controller with fake bus, ESC and HTTP endpoints."""
from pathlib import Path
import json,subprocess,hashlib,time,sys
from review_bb import review
root=Path(__file__).resolve().parent
file=root/'firmware/r7i_flight_cam/r7i_flight_cam.ino'
src=file.read_text('utf8')
def cut(a,b):
    i=src.index(a)
    return src[i:src.index(b,i+len(a))]+'\n'
rows=[r for r in map(json.loads,(root/'fixtures/yaw-samples.jsonl').read_text('utf8').splitlines()) if r.get('mode')==2]
assert len(rows)==196
cpp=r'''
#include <algorithm>
#include <array>
#include <cassert>
#include <cmath>
#include <cstdio>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#define R7I_TEST_HTTP
#include <iostream>
#include <string>
#include <map>
#include <random>
using namespace std;
struct String: string {
  using string::string; using string::operator=;
  float toFloat() const {return strtof(c_str(),nullptr);}
};
uint32_t now=100000,rng=145;
uint32_t millis(){return now;}
uint32_t esp_random(){return rng=rng*1664525+1013904223;}
void delay(uint32_t x){now+=x;}
int pg=0, PIN_PGOOD=0;
int digitalRead(int){return pg;}
float constrain(float x,float a,float b){return max(a,min(b,x));}
struct {void println(const char*){} template<class ...T> void printf(const char*,T...){} } Serial;
bool fail=false, accCal=true;
float rawG[3]={},rawA[3]={0,0,1};
bool imuRead(float *a,float *g){for(int i=0;i<3;i++){a[i]=rawA[i];g[i]=rawG[i];}return !fail;}
void dshotSend(int i,uint16_t v,bool,bool){assert(i>=0 && i<4 && (!v || (v>=48 && v<=2047)));}
uint32_t tofSeq=0,flowSeq=0; int flowX=0,flowY=0,flowQuality=0,tofStatus=0;
int rangeValue(uint32_t){return -1;}
const int CONTENT_LENGTH_UNKNOWN=-1,HTTP_POST=1;
#define PILOT_KEY "0123456789abcdef0123456789abcdef"
#define AP_KEY "0123456789abcdef"
string result, exportData;
struct MockServer{
  map<string,String> args;
  int verb=HTTP_POST;
  bool pair=true;
  String header(const char*){return pair?PILOT_KEY:"";}
  String arg(const char* k){return args[k];}
  int method(){return verb;}
  void sendHeader(const char*,const char*){}
  void setContentLength(int){}
  void send(int code,const char*,const char* data){if(code==200)exportData=data;else result=data;}
  void sendContent(const string& s){exportData+=s;}
} server;
void sendJson(const char*s){result=s;}
'''
cpp+=cut('static const int   DUTY_MAX','static const char* POS_NAME')
cpp+=cut('struct Params {','static Preferences')+cut('static float g_rot','static void paramsSave')
cpp+=cut('enum Mode {','// QMI8658 3 线')+cut('static volatile bool g_dshotHold','static constexpr uint32_t MOTOR_POLE_PAIRS')
cpp+=cut('static void writeMotors','static void boardInit')+cut('static void mixOutput','static void ctrlTask')
cpp+=cut('static bool canArm(String& why);','static const char OTA_HTML')
cpp+='struct Sample {int thr;float gyro;}; Sample samples[]={'+','.join('{%d,%.3ff}'%(r['sp'],r['gy']) for r in rows)+'};\n'
cpp+=(root/'plan1/flight_test.cpp').read_text('utf8')
cmd='set -eu; ulimit -c 0; d=$(mktemp -d); trap \'rm -f "$d/check"; rmdir "$d"\' EXIT; g++ -std=c++17 -O2 -Wall -Wno-misleading-indentation -Wno-unused-function -Wno-unused-variable -Werror=format -x c++ - -o "$d/check"; "$d/check"'
args=['bash','-c',cmd]
if sys.platform=='win32':args=['wsl.exe','-d','Ubuntu-22.04','-e',*args]
res=subprocess.run(args,input=cpp.encode(),stdout=subprocess.PIPE,stderr=subprocess.PIPE)
if res.returncode:
    print(res.stderr.decode(errors='ignore').replace('\0','').encode('ascii','ignore').decode()[-3000:])
    sys.exit(1)
summary,state,data=res.stdout.split(b'\n',2)
bb=review(data)
assert bb['frames']==10000 and bb['output_frames']>0
assert json.loads(state)['guard']==6
report=dict(source=hashlib.sha256(file.read_bytes()).hexdigest(),offline=True,unix=time.time(),**json.loads(summary),black_box=bb)
print(json.dumps(report,ensure_ascii=True))
dest=root/'logs'/'g6-validation'
dest.mkdir(parents=True,exist_ok=True)
(dest/'simulation.json').write_text(json.dumps(report,ensure_ascii=False,indent=2),'utf8')
(dest/'simulated-only.csv').write_bytes(data)
