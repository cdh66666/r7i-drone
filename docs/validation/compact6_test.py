"""Compile the real compact state encoder and decode both fixtures with the pilot's JS."""
from nav12_test import sketch,block
import tempfile,subprocess,json
from pathlib import Path

src=r'''
#include <cstdio>
#include <cstdint>
#include <cmath>
#include <string>
#include <cassert>
using String=std::string;
#define FW_VER "r7i-v12.40-rc12-nav6-bench"
struct {float yp=1.05f;} P;
struct {int softAPgetStationNum(){return 1;}} WiFi;
struct {int info(){return 12;}int reason=2,start=800,state=1;} ident168;
struct Range12{int status=0,seq=32,mm=21,at=980,nearStable=1;int value(uint32_t)const{return mm;}};
Range12 readRange(){return {};}
int millis(){return 1000;}
int escAgeMs(uint32_t t,uint32_t l){return t-l;}
bool canArm(String& why){why="光流未就绪";return false;}
bool gyroReady(uint32_t){return true;}
bool flowVerified(){return false;}
int bootId=12,armChallenge=31,lastSeq=654,g_armed=0,g_mode=0,g_thr=0,vbatMv=3860,g_loopHz=500,
    g_fault=0,imuOK=1,calibrating=0,escQuiet=1,escWaking=0,g_out[4]={},g_rpm[4]={},
    lastEscAt[4]={990,992,994,996},flowX=-1,flowY=2,flowSeq=300,flowQuality=21,flowSampleMs=981,
    g_altHold=1,g_posHold=1,g_altActive=0,g_posActive=0,hasBaro=1,baroAltMm=38,
    g_lowBatSt=0,g_autoLandSt=0,g_autoLandEn=1,bbSeq=11,bbCount=9550,bbReason=0,g_zeroMs=98,
    i2cFail=3,longPeriods=7,mixLimited=0,lastBbpAt=0,linkStage=0,g_lastStick=500;
float g_roll=1.1f,g_pitch=1.6f,g_yaw=-64.2f,g_gy=51.2f,altFiltMm=323,posEstX=.246f,posEstY=.189f;
''' +block('static bool pilotStateJson(', 'static void buildStateJson(')+r'''
int main(){
  char j[768];
  assert(!pilotStateJson(j,16));
  assert(pilotStateJson(j,sizeof j));puts(j);
  g_armed=g_mode=g_altActive=g_posActive=linkStage=1;
  g_thr=533;escQuiet=0;g_out[3]=650;g_rpm[1]=14970;
  assert(pilotStateJson(j,sizeof j));puts(j);
}
'''
with tempfile.TemporaryDirectory() as d:
    exe=Path(d)/'packet'
    subprocess.run(['g++','-std=c++17','-Werror=format','-x','c++','-','-o',str(exe)],input=src,text=True,check=True)
    samples=subprocess.check_output([exe],text=True).splitlines()
    assert all(len(x.encode())<400 for x in samples)
    print(json.dumps([json.loads(x) for x in samples]))
