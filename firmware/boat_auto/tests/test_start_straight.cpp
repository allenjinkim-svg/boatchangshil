// V4.11 defaults as uploaded: left trim 0%, first 3s after AS = equal-output straight, then PID.
#include "../AutoPilot.h"
#include <cassert>
#include <cstdio>
using namespace boat_auto;
static void feed(AutoPilot& p,uint32_t t,int lf,int lr,int rf,int rr,int f){
  int mm[]={lf,lr,rf,rr,f};for(int i=0;i<5;++i)p.ingest(i,mm[i],t);p.command("AH",t,true);p.tick(t,true);
}
int main(){
  const int side=(DEFAULT_CANAL_MM-240)/2;
  // 1m right of centre and 15deg heading: first 3s ignore it (straight, equal), then steer.
  AutoPilot p;p.begin(0);feed(p,6000,side+1000,side+1000,side-1000,side-1000,-1);assert(p.command("AS",6000,true));
  for(uint32_t t=6065;t<=8900;t+=65){feed(p,t,side+1027,side+1000,side-1027,side-1000,-1);
    auto s=p.snapshot();assert(s.state==CRUISE&&s.ctrlMode==MODE_STRAIGHT&&s.leftUs==s.rightUs);}
  assert(p.snapshot().leftUs==1580);
  for(uint32_t t=9000;t<=9600;t+=65)feed(p,t,side+1027,side+1000,side-1027,side-1000,-1);
  auto s=p.snapshot();assert(s.ctrlMode==MODE_BOTH&&s.leftUs<s.rightUs);       // steering back to the left
  // Arrival still brakes during the straight phase; near-wall still stops.
  AutoPilot q;q.begin(0);feed(q,6000,side,side,side,side,1500);q.command("AS",6000,true);
  feed(q,6065,side,side,side,side,1500);q.ingest(4,450,6100);assert(q.snapshot().state==BRAKE);
  AutoPilot w;w.begin(0);feed(w,6000,side,side,side,side,-1);w.command("AS",6000,true);
  feed(w,6065,90,side,side,side,-1);feed(w,6130,90,side,side,side,-1);assert(w.snapshot().reason==WALLCLOSE);
  // R: trim and straight time at runtime, neutral only, ranges checked; 240000 = straight for the whole run.
  AutoPilot r;r.begin(0);assert(!r.command("R 21 0",0,true)&&!r.command("R 0 240001",0,true)&&r.command("R 5 240000",0,true));
  feed(r,6000,side,side,side,side,-1);assert(r.command("AS",6000,true));assert(!r.command("R 0 0",6000,true));
  for(uint32_t t=6065;t<=8000;t+=65)feed(r,t,side+300,side,side,side,-1);
  s=r.snapshot();assert(s.ctrlMode==MODE_STRAIGHT&&s.leftUs==1584&&s.rightUs==1580&&s.leftTrimPct==5&&s.startStraightMs==240000);
  std::puts("PASS: V4.11 start straight 3s (equal outputs), left trim 0% default, R runtime trim/straight time");
}
