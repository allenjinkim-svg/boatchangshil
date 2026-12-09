// V4.15 fallback modes as uploaded: CROSS (one sensor per side), SINGLE (one side sensor), temporal heading.
#include "../AutoPilot.h"
#include <cassert>
#include <cstdio>
using namespace boat_auto;
static void feed(AutoPilot& p,uint32_t t,int lf,int lr,int rf,int rr,int f){
  int mm[]={lf,lr,rf,rr,f};for(int i=0;i<5;++i)p.ingest(i,mm[i],t);p.command("AH",t,true);p.tick(t,true);
}
static AutoPilot started(){AutoPilot p;p.begin(0);p.command("R 0 0",0,true);return p;} // no start-straight phase
int main(){
  static_assert(SINGLE_FALLBACK,"fallback on in the field build");
  const int side=(DEFAULT_CANAL_MM-240)/2; // 1300
  // CROSS: LF + RR only, 20cm right of centre -> P pulls left, no I, D from temporal angle (constant -> 0).
  {AutoPilot p=started();feed(p,6000,side+200,-1,-1,side-200,-1);assert(p.command("AS",6000,true));
   for(uint32_t t=6195;t<=8000;t+=195)feed(p,t,side+200,-1,-1,side-200,-1);
   auto s=p.snapshot();assert(s.ctrlMode==MODE_CROSS&&s.centerMm==200&&s.pUs<0&&s.iUs==0&&s.leftUs<s.rightUs);}
  // SINGLE: only LF -> offset from the left wall and canal width.
  {AutoPilot p=started();feed(p,6000,side+200,-1,-1,-1,-1);assert(p.command("AS",6000,true));
   for(uint32_t t=6195;t<=8000;t+=195)feed(p,t,side+200,-1,-1,-1,-1);
   auto s=p.snapshot();assert(s.ctrlMode==MODE_SINGLE&&s.centerMm==200&&s.pUs<0);}
  {AutoPilot p=started();feed(p,6000,-1,-1,-1,side-200,-1);assert(p.command("AS",6000,true));
   for(uint32_t t=6195;t<=8000;t+=195)feed(p,t,-1,-1,-1,side-200,-1);
   auto s=p.snapshot();assert(s.ctrlMode==MODE_SINGLE&&s.centerMm==200);}               // right wall close -> right of centre
  // Temporal angle: only LF, distance growing 40mm per 195ms (drifting right) -> clockwise heading, D turns left.
  {AutoPilot p=started();feed(p,6000,side,-1,-1,-1,-1);assert(p.command("AS",6000,true));
   int d=side;for(uint32_t t=6195;t<=7400;t+=195){d+=40;feed(p,t,d,-1,-1,-1,-1);}
   auto s=p.snapshot();assert(s.ctrlMode==MODE_SINGLE&&s.heading10>100&&s.dUs<0);
   // ... and the same drift seen by a right sensor closing in gives the same sign.
   AutoPilot q=started();feed(q,6000,-1,-1,-1,side,-1);assert(q.command("AS",6000,true));
   d=side;for(uint32_t t=6195;t<=7400;t+=195){d-=40;feed(q,t,-1,-1,-1,d,-1);}
   assert(q.snapshot().heading10>100&&q.snapshot().dUs<0);}
  // Back to BOTH as soon as all four return; BLIND only with no side sensor at all.
  {AutoPilot p=started();feed(p,6000,side,-1,-1,side,-1);assert(p.command("AS",6000,true));
   for(uint32_t t=6195;t<=6800;t+=195)feed(p,t,side,-1,-1,side,-1);assert(p.snapshot().ctrlMode==MODE_CROSS);
   feed(p,6995,side,side,side,side,-1);assert(p.snapshot().ctrlMode==MODE_BOTH);
   for(uint32_t t=7190;t<=8500;t+=195)feed(p,t,-1,-1,-1,-1,-1);assert(p.snapshot().ctrlMode==MODE_BLIND);}
  // Inconsistent cross pair (sum far from the canal width) is not trusted -> SINGLE not used either -> blind.
  {AutoPilot p=started();feed(p,6000,300,-1,-1,300,-1);assert(p.command("AS",6000,true));
   for(uint32_t t=6195;t<=7000;t+=195)feed(p,t,300,-1,-1,300,-1);assert(p.snapshot().ctrlMode==MODE_BLIND);}
  // AF 0 turns the fallback off (LF + RR only -> blind), AF 1 back on; neutral only.
  {AutoPilot p=started();assert(p.snapshot().fallback==1&&!p.command("AF 2",0,true)&&p.command("AF 0",0,true));
   feed(p,6000,side,-1,-1,side,-1);assert(p.command("AS",6000,true)&&!p.command("AF 1",6000,true));
   for(uint32_t t=6195;t<=7000;t+=195)feed(p,t,side,-1,-1,side,-1);assert(p.snapshot().ctrlMode==MODE_BLIND&&p.snapshot().fallback==0);}
  // V4.16 centring angle: default 12deg -> pull capped at Kd*12deg (31us at Kd 150); AD changes it.
  {AutoPilot p=started();assert(p.snapshot().centerDeg==12&&!p.command("AD 2",0,true)&&!p.command("AD 21",0,true));
   feed(p,6000,side+500,side+500,side-500,side-500,-1);assert(p.command("AS",6000,true));
   for(uint32_t t=6065;t<=7000;t+=65)feed(p,t,side+500,side+500,side-500,side-500,-1);
   assert(p.snapshot().pUs==-31);
   AutoPilot q=started();assert(q.command("AD 20",0,true)&&q.command("P 168 90 300",0,true));
   feed(q,6000,side+500,side+500,side-500,side-500,-1);assert(q.command("AS",6000,true));
   for(uint32_t t=6065;t<=7000;t+=65)feed(q,t,side+500,side+500,side-500,side-500,-1);
   assert(q.snapshot().pUs==-60);}                                   // Kd300*20deg=105 -> capped at 60
  std::puts("PASS: V4.16 centring angle AD (12 default), V4.15 fallback CROSS/SINGLE (AF toggle), temporal heading sign, recovery to BOTH, inconsistent pair rejected");
}
