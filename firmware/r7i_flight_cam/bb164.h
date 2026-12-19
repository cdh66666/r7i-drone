#pragma once
#include <stdint.h>
#include <string.h>
struct Page164 {
  uint32_t id;
  uint16_t rows, used;
  uint8_t data[2040];
};
static_assert(sizeof(Page164)==2048 && sizeof(BBRec)%2==0 && sizeof(BBRec)<=192,"layout");
struct Codec164 {
  enum { W=sizeof(BBRec)/2, Mask=(W+8)/8 };
  uint16_t prev[W]={};
  // Change mask + signed byte residual, -128 escapes to absolute word.
  int encode(const BBRec& r,uint8_t* dst){
    uint16_t cur[W]; memcpy(cur,&r,sizeof r);
    memset(dst,0,Mask); int n=Mask;
    for(int j=0;j<W;j++){
      uint16_t d=cur[j]-prev[j];
      if(!d)continue;
      dst[j/8]|=1u<<(j%8);
      if(d<=127 || d>=65409)dst[n++]=uint8_t(d);
      else {dst[n++]=128; memcpy(dst+n,cur+j,2); n+=2;}
    }
    memcpy(prev,cur,sizeof r);
    if(n>=Mask+(int)sizeof r){dst[Mask-1]=128;memcpy(dst+Mask,&r,sizeof r);return Mask+sizeof r;}
    // The last bit is reserved even when W is divisible by eight.
    return n;
  }
  bool read(const Page164& p,int& pos,BBRec& r){
    if(p.used>sizeof p.data || pos<0 || pos>=p.used)return false;
    const auto* src=p.data+pos;
    if(pos+Mask>p.used)return false;
    if(src[Mask-1]&128){
      if(pos+Mask+sizeof r>p.used)return false;
      memcpy(prev,src+Mask,sizeof r);pos+=Mask+sizeof r;
    }else{
      pos+=Mask;
      for(int j=0;j<W;j++)if(src[j/8]&(1u<<(j%8))){
        if(pos>=p.used)return false;
        int b=p.data[pos++];
        if(b==128){if(pos+2>p.used)return false;memcpy(prev+j,p.data+pos,2);pos+=2;}
        else prev[j]+=b>128?b-256:b;
      }
    }
    memcpy(&r,prev,sizeof r);return true;
  }
};
struct Ring164 {
  Page164* pages=nullptr; int cap=0, count=0;
  uint32_t last=0, evicted=0;
  Codec164 codec;
  Page164& page(uint32_t id){return pages[(id-1)%cap];}
  void append(const BBRec& r){
    uint8_t buf[Codec164::Mask+3*Codec164::W];
    int n=last?codec.encode(r,buf):0;
    if(!last || page(last).used+n>2040){
      ++last;auto& p=page(last);
      if(last>(uint32_t)cap){count-=p.rows;evicted+=p.rows;}
      p.id=last;p.rows=p.used=0;
      codec=Codec164{};n=codec.encode(r,buf);
    }
    auto& p=page(last);memcpy(p.data+p.used,buf,n);p.used+=n;++p.rows;++count;
  }
  uint32_t first()const{return last>(uint32_t)cap?last-cap+1:1;}
};
