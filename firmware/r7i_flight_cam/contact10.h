#pragma once
#include <stdint.h>
#include <math.h>
// Only a completed takeoff can enter this terminal state. Require both height
// sources and multiple recent, distinct returns. A stale measurement never counts.
struct Contact10 {
    uint32_t first=0,last=0,id=0;
    int initial=0;
    unsigned count=0;
    bool flew=false,locked=false;
    bool step(bool armed,bool landing,uint32_t now,uint32_t seq,int range,float height){
        if(!armed){*this=Contact10{};return false;}
        if(locked)return true;
        if(range>150 && height>120)flew=true;
        if(!flew||!landing||range<=0||range>35||!(height>=0 && height<=35)){
            count=0;id=seq;return false;
        }
        if(now-last>85)count=0;
        if(seq==id)return false;
        id=seq; last=now;
        if(!count){first=now;initial=range;}
        ++count;
        if(count>=5 && now-first>=145){
            if(abs(range-initial)<=10)locked=true;
            else count=0;
        }
        return locked;
    }
};
