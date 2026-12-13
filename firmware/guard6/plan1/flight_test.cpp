static BBRec storage[BBN];
void step(int ms=2){
  now+=ms;
  batteryAt=now;
  for(int i=0;i<4;i++){lastEscAt[i]=now;g_tlmOk[i]++;}
  if(stopPending){disarm(0);stopPending=false;}
  controlStep(ms*.001f);
}
void idle(){
  stopPending=false;disarm(0);pg=0;fail=false;g_fault=0;
  server.pair=true;server.verb=HTTP_POST;server.args.clear();paramsDefault();
  bb=storage;g_loopHz=500;vbatMv=3950;imuPresent=chimeDone=imuOK=true;
  lastUnsteadyMs=now-3000;attSeeded=false;
  lastGoodImuMs=now;zeroReq=false;retryBootZero=false;
  rollF=pitchF=yawF=0;
  for(int i=0;i<4;i++)g_rpm[i]=0;
  for(int i=0;i<3;i++){rawA[i]=fa[i]=(i==2);gb[i]=fg[i]=rawG[i]=0;}
  for(int i=0;i<550;i++)step();
  String why;
  assert(canArm(why));
}
void arm(){
  server.args={{"on","1"}};
  server.args["challenge"]=to_string(armChallenge); server.args["tick"]=to_string(now);
  handleArm();assert(g_armed && lease && !g_thr && !lastSeq);
  server.args={{"thr","0"},{"r","0"},{"p","0"},{"y","0"},{"seq","1"}};
  server.args["lease"]=to_string(lease);server.args["tick"]=to_string(now);
  server.args["thr"]="1";handleStick();assert(!lastSeq);
  server.args["thr"]="0";handleStick();assert(lastSeq==1);
}
void power(){
  idle();arm();g_thr=750; slewThr=750;armRamp=1;
  for(int i=0;i<4;i++)g_rpm[i]=16000;
  step();assert(g_out[0]>600);
}
void stopped(int fault){
  assert(!g_armed && !lease && !g_thr && !g_mode && (g_fault&fault)==fault);
  for(int i:g_out)assert(i==0);
}
int main(){
  idle();String why;
  pollEscIdle();
  now+=45001;for(int i=0;i<4;i++)lastEscAt[i]=now;
  g_rpm[1]=5;pollEscIdle();assert(!escQuiet);g_rpm[1]=0;
  pollEscIdle();assert(!escQuiet);
  now+=44999;for(int i=0;i<4;i++)lastEscAt[i]=now;
  pollEscIdle();assert(!escQuiet);
  now+=1;pollEscIdle();assert(escQuiet && !canArm(why) && !g_armed);
  server.pair=false;handleWake();assert(escQuiet);
  server.pair=true;handleWake();assert(!escQuiet && escWaking && !canArm(why));
  now+=2000;pollEscIdle();assert(escWaking);
  for(int i=0;i<4;i++)lastEscAt[i]=now;
  pollEscIdle();assert(!escWaking && !g_armed && !lease);
  idle();arm();handleQuiet();pollEscIdle();assert(!escQuiet);disarm(0);
  idle();
  for(int i=0;i<14;i++){
    switch(i){
    case 0: pg=1;break;
    case 1: g_rpm[2]=18;break;
    case 2: g_loopHz=420;break;
    case 3: P.sgP=1;break;
    case 4: vbatMv=3590;break;
    case 5: g_gy=6;break;
    case 6: accCal=false;break;
    case 7: P.yp=0;break;
    case 8: g_roll=10;break;
    case 9: bb=nullptr;break;
    case 10: lastEscAt[2]=now-300;break;
    case 11: P.ri=NAN;break;
    case 12: imuOK=false;break;
    case 13: otaOpen=true;break;
    }
    assert(!canArm(why));accCal=true;otaOpen=false;idle();
  }
  retryBootZero=true;imuOK=false;rawG[0]=-2.32f;rawG[1]=1.2f;
  for(int i=0;i<1300;i++)step();
  assert(imuOK && gyroReady(now) && fabs(g_gp)<.01 && fabs(g_gr)<.01);
  idle();bootId=23;
  PilotPacket v={};memcpy(v.kind,"G6Q0",4);memcpy(v.key,PILOT_KEY,32);v.nonce=345;
  assert(acceptPacket(v) && !g_armed);v.throttle=1;assert(!acceptPacket(v));v.throttle=0;
  memcpy(v.kind,"G6C1",4);assert(!acceptPacket(v));arm();
  v.boot=bootId;v.id=lease;v.seq=2;v.tick=now;v.r=1;v.throttle=455;
  v.key[0]^=1;assert(!acceptPacket(v));v.key[0]^=1;
  v.boot++;assert(!acceptPacket(v));v.boot--;
  v.seq++;assert(!acceptPacket(v));v.seq--;
  v.r=2;assert(!acceptPacket(v));v.r=1;
  assert(acceptPacket(v) && g_stkRoll==1 && lastSeq==2 && g_thr==455);
  now+=90;assert(acceptPacket(v) && g_lastStick==now-90);
  v.throttle++;assert(!acceptPacket(v));handleStop();step();assert(!acceptPacket(v));stopped(0);
  idle();arm();
  auto saved=server.args;
  for(auto e:map<string,string>{{"t","10"},{"n","1001"},{"large","4294967296"},{"neg","-1"},{"d","1.2"},{"e","1e3"},{"b",""},{"a","2a"}}){
    server.args=saved;server.args["seq"]="2";server.args["thr"]=e.second;
    if(e.first!="t"){handleStick();assert(lastSeq==1 && !g_thr);}
  }
  for(auto invalid:{"-1.0001","1.1","nan","inf","1e0","-","."," 1","1x","1.0.0",""}){
    server.args=saved;server.args["seq"]="2";server.args["r"]=invalid;
    handleStick();assert(lastSeq==1 && !g_thr);
  }
  for(int i=0;i<6;i++){
    server.args=saved;server.args["seq"]="2";server.args["thr"]="500";
    if(i==0)server.pair=false;
    if(i==1)server.verb=0;
    if(i==2)server.args["lease"]="0";
    if(i==3)server.args["tick"]=to_string(now-351);
    if(i==4)server.args["seq"]="1";
    if(i==5)server.args["tick"]=to_string(now+1);
    handleStick();assert(lastSeq==1 && !g_thr);server.verb=HTTP_POST;server.pair=true;
  }
  server.args["tick"]=to_string(now);handleStick(); assert(g_thr==500 && lastSeq==2);
  step();assert(g_out[0]<=1);
  handleStop();step();stopped(0);handleStick();step();stopped(0);
  for(uint32_t start:{100000u,4294967000u}) {
    power(); now=start; g_lastStick=now;
    for(int i=0;i<250;i++)step();
    assert(g_armed);step();stopped(F_LINK);
    now=100000;
  }
  power();fail=true;step();step();assert(g_armed);step();stopped(F_IMU);
  power();rollF=75;kR.seed(75);step();stopped(F_TILT);
  power();rawG[2]=-320;for(int i=0;i<100;i++)step();stopped(F_YAW);
  power();g_rpm[2]=0;for(int i=0;i<100;i++)step();stopped(F_ESC);
  power();vbatMv=2900;for(int i=0;i<280;i++){g_lastStick=now;step();}stopped(F_BATT);
  power();g_thr=0;step();for(int i:g_out)assert(!i);
  mt19937 gen(1);
  int o[4],opposing=0,neutral=0;
  for(int i=0;i<200000;i++){
    int t=gen()%901;float r=int(gen()%1801)-900,p=int(gen()%1801)-900,y=int(gen()%1801)-900;
    mixOutput(t,r,p,y,o);
    for(int v:o)assert(v>=(t>=180?55:0) && v<=900 && (t>0 || !v));
    assert(o[0]+o[1]+o[2]+o[3]<=4*t);
    assert((o[0]-o[1]+o[2]-o[3])*r>=0 && (o[0]+o[1]-o[2]-o[3])*p>=0);
    assert((-o[0]+o[1]+o[2]-o[3])*y>=0);
  }
  for(auto s:samples){
    mixOutput(s.thr,0,0,-P.yp*s.gyro,o);
    const int diff=o[1]-o[0];if(diff){assert(diff*s.gyro<0);opposing++;}else neutral++;
  }
  // Normalized rigid body around hover. Vary acceleration per output unit and motor lag.
  // Physical constants are sensitivity assumptions, never identified flight parameters.
  int runs=0;
  float worst=0,worstYaw=0,worstMove=0,peak=0;
  for(float k:{12.f,22.f,36.f,54.f})for(float lag:{.012f,.025f,.045f,.060f})
  for(float ky:{1.1f,2.4f,4.2f})for(int sign:{-1,1}){
    power();
    float a=sign*5,b=-sign*4,p=0,q=0,r=sign*55;
    float motor[4]={675,675,675,675};
    rollF=a;pitchF=b;kR.seed(a);kP.seed(b);pidY.reset(r);
    for(int i=0;i<11500;i++){
      float t=i*.002f;
      if(i%25==0){g_lastStick=now;lastSeq++;}
      g_stkRoll=(t>=4 && t<6)?sign*.75f:0;
      g_stkPitch=(t>=4 && t<6)?sign*-.5f:0;
      g_stkYaw=(t>=7 && t<9)?sign*.6f:0;
      rawG[0]=-q;rawG[1]=-p;rawG[2]=-r;
      rawA[0]=rawA[1]=0;rawA[2]=1;
      step();assert(g_armed);
      for(int j=0;j<4;j++){motor[j]+=(g_out[j]-motor[j])*(.002f/lag);g_rpm[j]=int(24*motor[j]);}
      auto thrust=[&](int j){return (motor[j]*motor[j]-675.f*675.f)/(2.f*675.f);};
      const float f0=thrust(0),f1=thrust(1),f2=thrust(2),f3=thrust(3);
      p+=.002f*(k*(f0-f1+f2-f3)/4-.6f*p);
      q+=.002f*(.9f*k*(f0+f1-f2-f3)/4-.6f*q);
      r+=.002f*(ky*(-f0+f1+f2-f3)/4-.45f*r+sign*8.f);
      a+=.002f*(p+(q*sinf(a/R2D)+r*cosf(a/R2D))*tanf(b/R2D));
      b+=.002f*(q*cosf(a/R2D)-r*sinf(a/R2D));
      peak=max(peak,max(fabs(a),fabs(b)));
      if(i==1500){worst=max(worst,max(fabs(a),fabs(b)));worstYaw=max(worstYaw,fabs(r));}
      if(i==2950){worstMove=max(worstMove,max(fabs(a-6.f*sign),fabs(b+4.f*sign)));}
    }
    runs++;
  }
  assert(runs==96 && peak<10 && worst<.5 && worstMove<.75 && worstYaw<10);
  disarm(0);handleState();string state=result;handleBB();
  printf("{\"arm_blocks\":14,\"mixtures\":200000,\"opposing\":%d,\"neutral\":%d,\"models\":%d,\"peak_deg\":%.3f,\"error_at_3s_deg\":%.3f,\"yaw_at_3s_dps\":%.3f,\"tracking_at_1_9s_deg\":%.3f}\n",opposing,neutral,runs,peak,worst,worstYaw,worstMove);
  cout<<state<<"\n"<<exportData;
}
