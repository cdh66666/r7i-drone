"""Linux/WSL host checks against actual sketch declarations and serializer."""
import subprocess,tempfile,csv
from pathlib import Path
root=Path(__file__).resolve().parents[2]
sketch=root/'firmware/r7i_flight_cam'
s=(sketch/'r7i_flight_cam.ino').read_text()
struct=s[s.index('struct BBRec {'):s.index('#include "bb164.h"')]
head=s.split('server.sendContent("ms,thr,')[1].split('\\n"')[0]
columns=('ms,thr,'+head).split(',')
with open(root/'docs/validation/v12.39-r-blackbox-verified.csv') as f:
    next(f)
    assert next(csv.reader(f))==columns[:55] and len(columns)==74
formatting=s[s.index('    char l[640];',s.index('static void handleBB(')):s.index('    chunk += l;',s.index('static void handleBB('))]
code=r'''
#include <cassert>
#include <cstdio>
#include <cstdint>
#include <random>
#include <vector>
#include <string>
struct Stop { Stop client(){return *this;} void stop(){abort();} } server;
''' +struct + r'''
#include "bb164.h"
void print(BBRec r){
''' +formatting + r'''
 puts(l);
}
int main(){
  std::mt19937 rng(71);
  static Page164 page[13];
  Ring164 ring;ring.cap=13;ring.pages=page;
  std::vector<BBRec> input(40000);
  for(int i=0;i<40000;i++){
    auto &r=input[i];
    if(i%3==0)for(size_t j=0;j<sizeof r;j++)((uint8_t*)&r)[j]=rng();
    if(i%3==1) r=input[i-1];
    r.logTick=i+1;r.imuUs=0xfffff000u+i*2000;
    r.raw[5]=int16_t(i-20000);r.rawStatus=i&7;
    ring.append(r);
    if(i%59==0||i==39999){
      unsigned index=ring.evicted;
      for(auto k=ring.first();k<=ring.last;k++){
        auto &p=ring.page(k);Codec164 c;int pos=0;
        for(int j=0;j<p.rows;j++){
          BBRec out{};
          assert(c.read(p,pos,out));
          assert(!memcmp(&out,&input[index++],sizeof out));
        }
        assert(pos==p.used);
        BBRec out{};assert(!c.read(p,pos,out));
        Page164 cut=p;cut.used--;pos=0;c=Codec164{};
        for(int j=0;j<p.rows;j++)assert(c.read(cut,pos,out)==(j+1<p.rows));
      }
      assert(index==unsigned(i+1) && ring.evicted+ring.count==index);
    }
  }
  BBRec r{};memset(&r,0xff,sizeof r);r.raw[0]=-32768;r.raw[5]=32767;r.rawStatus=7;
  print(r);
  fprintf(stderr,"record=%zu mask=%d worst=%zu rows/page>=%zu\n",sizeof r,Codec164::Mask,sizeof r+Codec164::Mask,2040/(sizeof r+Codec164::Mask));
}'''
with tempfile.TemporaryDirectory() as tmp:
    exe=tmp+'/bbtest'
    subprocess.run(['g++','-O2','-std=c++17','-Werror=format','-Wall','-fsanitize=undefined','-fno-sanitize-recover','-I'+str(sketch),'-x','c++','-','-o',exe],input=code,text=True,check=True)
    row=subprocess.check_output([exe],text=True).strip().split(',')
    assert len(row)==74 and list(map(int,row[55:64]))==[4294967295,4294967295,-32768,-1,-1,-1,-1,32767,7]
    assert list(map(int,row[64:]))==[-1]*10
    print('PASS 40000 records, ring wrap, truncation, timestamp wrap, 55-column prefix, raw extrema')
from decode_raw10 import convert
from io import StringIO
src=StringIO()
w=csv.DictWriter(src,fieldnames=columns)
w.writeheader()
for i,ts in enumerate([4294966296,1000,7000]):
    w.writerow(dict(imuUs=ts,flowUs=1200,flowSeq=min(1,i),logTick=i+1,flight=1,
                    rawAx=-4096,rawAy=2048,rawAz=-4096,rawGx=-64,rawGy=64,rawGz=64,rawStatus=5))
src.seek(0)
out=StringIO()
convert(src,out)
out.seek(0)
decoded=list(csv.DictReader(out))
assert decoded[1]['dtUs']=='2000' and decoded[1]['flowAgeUs']=='-200'
assert decoded[1]['ax_g']=='1.0' and decoded[1]['gz_dps']=='-1.0'
assert decoded[1]['freshFlow']=='1' and decoded[2]['freshFlow']=='0' and decoded[2]['gap']=='1'
