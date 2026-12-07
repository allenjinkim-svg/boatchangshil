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
  assert(p.snapshot().leftUs==SPEED_BASE_DEFAULT);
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
  s=r.snapshot();assert(s.ctrlMode==MODE_STRAIGHT&&s.leftUs==1500+int((SPEED_BASE_DEFAULT-1500)*1.05f+.5f)&&s.rightUs==SPEED_BASE_DEFAULT&&s.leftTrimPct==5&&s.startStraightMs==240000);
  // O: sonar pattern switch (1 = 3 groups, 0 = 5 singles), neutral only, reported in the snapshot.
  AutoPilot o;o.begin(0);assert(o.snapshot().sonarGrouped==1&&!o.command("O 2",0,true)&&o.command("O 0",0,true)&&o.snapshot().sonarGrouped==0);
  feed(o,6000,side,side,side,side,-1);assert(o.command("AS",6000,true)&&!o.command("O 1",6000,true));
  // V4.14: defaults 1590/1600, brake 1s (AB ms, 0 = plain stop).
  static_assert(SPEED_BASE_DEFAULT==1590&&SPEED_MAX_DEFAULT==1600&&BRAKE_MS_DEFAULT==1000,"V4.14 defaults");
  {AutoPilot b;b.begin(0);assert(b.snapshot().brakeMs==1000&&!b.command("AB 5001",0,true)&&!b.command("AB x",0,true));
   feed(b,6000,side,side,side,side,1500);assert(b.command("AS",6000,true));feed(b,6065,side,side,side,side,1500);
   b.ingest(4,450,6100);assert(b.snapshot().state==BRAKE);
   for(uint32_t u=6120;u<=7080;u+=20){b.command("AH",u,true);b.tick(u,true);}
   assert(b.snapshot().state==BRAKE&&b.snapshot().leftUs==1290);
   for(uint32_t u=7100;u<=7140;u+=20){b.command("AH",u,true);b.tick(u,true);}
   assert(b.snapshot().state==DONE&&b.snapshot().leftUs==1500);
   assert(b.command("AB 0",7200,true));feed(b,7300,side,side,side,side,1500);assert(b.command("AS",7300,true));
   feed(b,7365,side,side,side,side,1500);b.ingest(4,450,7400);assert(b.snapshot().state==DONE&&b.snapshot().leftUs==1500);}
  std::puts("PASS: V4.14 1s brake AB + 1590/1600, V4.13 sonar pattern O, V4.11 start straight 3s (equal outputs), left trim 0% default, R runtime trim/straight time");
}
