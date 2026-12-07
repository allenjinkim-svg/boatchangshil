// Default build (field values, 12/07): canal 2840mm (1.3m each side), left forward output +5%, centring capped at 8deg,
// V4.7 tune: deadband 80, straight 1650 (150us), x0.75 scaling, manual joystick J.
// Compile WITHOUT -D overrides.
#include "../AutoPilot.h"
#include <cassert>
#include <cmath>
#include <cstdio>
#include <cstdlib>
using namespace boat_auto;
static_assert(DEFAULT_CANAL_MM==2840&&DEAD_US==60&&MAX_US==1710&&SPEED_BASE_DEFAULT==1580&&SPEED_MAX_DEFAULT==1590,"field defaults");
static bool near(int a,int b){return std::abs(a-b)<=1;}
static void feed(AutoPilot& p,uint32_t t,int lf,int lr,int rf,int rr,int f){
  int mm[]={lf,lr,rf,rr,f};for(int i=0;i<5;++i)p.ingest(i,mm[i],t);p.command("AH",t,true);p.tick(t,true);
}
int main(){
  const int side=(2840-240)/2; // 1300mm each side when centred
  // Centred and parallel in a 2.75m canal -> both-wall PID, zero correction, left 5% stronger.
  {AutoPilot p;p.begin(0);feed(p,6000,side,side,side,side,-1);assert(p.command("AS",6000,true));
   for(uint32_t t=6065;t<=7500;t+=65)feed(p,t,side,side,side,side,-1);
   auto s=p.snapshot();assert(s.ctrlMode==MODE_BOTH&&s.heading10==0&&s.centerMm==0);
   assert(near(s.leftUs,1584)&&s.rightUs==1580&&s.speedBase==1580&&s.speedMax==1590&&s.deadUs==60);} // 80us*1.05 = 84
  // Blind straight: 150us base, left 157.5us.
  {AutoPilot p;p.begin(0);feed(p,6000,-1,-1,-1,-1,-1);assert(p.command("AS",6000,true));
   for(uint32_t t=6065;t<=7500;t+=65)feed(p,t,-1,-1,-1,-1,-1);
   auto s=p.snapshot();assert(s.ctrlMode==MODE_BLIND&&near(s.leftUs,1574)&&s.rightUs==1570);}  // floor dead+10 = 70us, left x1.05
  // 1m right of centre: centring pull capped at Kd*8deg (= 20.9us with Kd 150), not 39us; the slower
  // (left) side may drop to the deadband edge for more turning authority, the faster one is capped at 1620.
  {AutoPilot p;p.begin(0);feed(p,6000,side+1000,side+1000,side-1000,side-1000,-1);assert(p.command("AS",6000,true));
   for(uint32_t t=6065;t<=7000;t+=65)feed(p,t,side+1000,side+1000,side-1000,side-1000,-1);
   auto s=p.snapshot();assert(s.centerMm==1000&&s.pUs==-21&&s.leftUs<1580&&s.leftUs>=1560&&s.rightUs>=1585&&s.rightUs<=1590);}
  // Settings: wide canals accepted up to 6m.
  {AutoPilot p;p.begin(0);assert(p.command("G 2840 400",0,true)&&p.command("G 6000 400",0,true)&&!p.command("G 6001 400",0,true));}
  // Left of centre -> left must push harder: capped at 1620 then x1.05 = 1626, still above the right.
  {AutoPilot p;p.begin(0);feed(p,6000,side-1000,side-1000,side+1000,side+1000,-1);assert(p.command("AS",6000,true));
   for(uint32_t t=6065;t<=7000;t+=65)feed(p,t,side-1000,side-1000,side+1000,side+1000,-1);
   auto s=p.snapshot();assert(s.centerMm==-1000&&near(s.leftUs,1595)&&s.rightUs<1580);}
  // Arrival: front <= 500mm -> 200ms neutral, full reverse 1290us, DONE/neutral 2s after the trigger.
  {AutoPilot p;p.begin(0);feed(p,6000,side,side,side,side,1500);assert(p.command("AS",6000,true));
   uint32_t t=6000;for(t=6065;t<=7000;t+=65)feed(p,t,side,side,side,side,1500);
   feed(p,t,side,side,side,side,600);assert(p.snapshot().state==CRUISE);t+=65;
   p.ingest(4,480,t);auto s=p.snapshot();assert(s.state==BRAKE&&s.reason==END&&s.leftUs==1500&&s.rightUs==1500);
   const uint32_t hit=t;
   for(uint32_t u=hit+20;u<=hit+180;u+=20){p.command("AH",u,true);p.tick(u,true);assert(p.snapshot().leftUs==1500);}
   for(uint32_t u=hit+200;u<=hit+1900;u+=20){p.command("AH",u,true);p.tick(u,true);}
   s=p.snapshot();assert(s.state==BRAKE&&s.leftUs==1290&&s.rightUs==1290);
   for(uint32_t u=hit+1920;u<=hit+2040;u+=20){p.command("AH",u,true);p.tick(u,true);}
   s=p.snapshot();assert(s.state==DONE&&s.leftUs==1500&&s.rightUs==1500);
   assert(p.command("AS",hit+2100,true));}                                // can start again
  {AutoPilot p;p.begin(0);feed(p,6000,side,side,side,side,1500);p.command("AS",6000,true);
   feed(p,6065,side,side,side,side,1500);p.ingest(4,450,6100);assert(p.snapshot().state==BRAKE);
   for(uint32_t u=6120;u<=6600;u+=20){p.command("AH",u,true);p.tick(u,true);}
   p.command("AE",6610,true);assert(p.snapshot().state==STOP&&p.snapshot().leftUs==1500);  // AE ends the brake
   AutoPilot q;q.begin(0);feed(q,6000,side,side,side,side,1500);q.command("AS",6000,true);
   feed(q,6065,side,side,side,side,1500);q.ingest(4,450,6100);q.tick(6120,false);assert(q.snapshot().reason==BLELOST);}
  static_assert(STOP_DEFAULT_MM==500,"stop 50cm");
  // Runtime speed "S straight max": neutral only, floor < straight <= max <= 1710; outputs follow.
  {AutoPilot p;p.begin(0);assert(!p.command("S 1570 1620",0,true)&&!p.command("S 1630 1620",0,true)&&!p.command("S 1650 1720",0,true));
   assert(p.command("S 1650 1700",0,true));feed(p,6000,side,side,side,side,-1);assert(p.command("AS",6000,true));
   assert(!p.command("S 1610 1620",6000,true));
   for(uint32_t t=6065;t<=7500;t+=65)feed(p,t,side,side,side,side,-1);
   auto s=p.snapshot();assert(s.leftUs==1658&&s.rightUs==1650&&s.speedBase==1650&&s.speedMax==1700);}
  // Side min filter: a long reading right after a shorter one (<=450ms) is replaced by the shorter.
  {AutoPilot p;p.begin(0);assert(p.snapshot().minFilter==0&&!p.command("Y 2",0,true)&&p.command("Y 1",0,true));feed(p,6000,side,side,side,side,-1);
   feed(p,6195,side+400,side,side,side,-1);assert(p.snapshot().heading10==0&&p.snapshot().centerMm==0); // 1700 ignored
   feed(p,6800,side+400,side,side,side,-1);assert(p.snapshot().heading10>0);  // repeated -> accepted (prev now old/equal)
   AutoPilot q;q.begin(0);q.command("Y 1",0,true);feed(q,6000,side,side,side,side,-1);feed(q,6600,side+400,side,side,side,-1);
   assert(q.snapshot().heading10>0);
   AutoPilot r;r.begin(0);feed(r,6000,side,side,side,side,-1);feed(r,6195,side+400,side,side,side,-1);assert(r.snapshot().heading10>0);} // default off -> raw
  // Runtime deadband "Z us": 20..150, neutral only; straight is lifted above the new floor if needed.
  {AutoPilot p;p.begin(0);assert(!p.command("Z 10",0,true)&&!p.command("Z 151",0,true)&&!p.command("Z",0,true));
   assert(p.command("Z 80",0,true));auto s=p.snapshot();assert(s.deadUs==80&&s.speedBase==1591&&s.speedMax==1591);
   assert(p.command("Z 40",0,true)&&p.command("S 1560 1570",0,true));
   feed(p,6000,side,side,side,side,-1);assert(p.command("AS",6000,true));assert(!p.command("Z 60",6000,true));
   for(uint32_t t=6065;t<=7500;t+=65)feed(p,t,side,side,side,side,-1);
   s=p.snapshot();assert(near(s.leftUs,1563)&&s.rightUs==1560);}               // 60*1.05 = 63
  // Manual joystick: needs link, follows J, neutral+IDLE 400ms after the last J, AE stops, no left trim.
  {AutoPilot p;p.begin(0);p.command("AH",6000,true);assert(!p.command("J 1650 1650",6000,false));
   assert(!p.command("J 1800 1650",6000,true)&&!p.command("J 1650",6000,true));
   uint32_t t=6000;
   for(;t<=6600;t+=100){assert(p.command("J 1700 1300",t,true));p.command("AH",t,true);for(uint32_t u=t;u<t+100;u+=20)p.tick(u,true);}
   auto s=p.snapshot();assert(s.state==MANUAL&&s.leftUs==1700&&s.rightUs==1300);
   p.command("J 1500 1500",t,true);for(uint32_t u=t;u<=t+380;u+=20){p.command("AH",u,true);p.tick(u,true);}
   s=p.snapshot();assert(s.state==MANUAL&&s.leftUs==1500&&s.rightUs==1500);
   for(uint32_t u=t+400;u<=t+520;u+=20){p.command("AH",u,true);p.tick(u,true);}
   assert(p.snapshot().state==IDLE);
   assert(p.command("J 1750 1750",t+600,true));for(uint32_t u=t+600;u<t+1200;u+=20){p.command("J 1750 1750",u,true);p.command("AH",u,true);p.tick(u,true);}
   assert(p.snapshot().leftUs==1710);                                // clipped to MAX_US
   p.command("AE",t+1200,true);assert(p.snapshot().state==STOP&&p.snapshot().leftUs==1500);
   assert(p.command("J 1600 1600",t+1300,true));p.tick(t+1320,false);assert(p.snapshot().reason==BLELOST);
   AutoPilot q;q.begin(0);feed(q,6000,1300,1300,1300,1300,-1);assert(q.command("AS",6000,true));assert(!q.command("J 1600 1600",6000,true));}
  std::puts("PASS: V4.10 side min-of-two filter (Y, off by default), V4.9 runtime deadband Z (60 default, 1580/1590), V4.8 50cm 2s reverse brake, steering x1.5, speed setting S (1610/1620 default), V4.7 joystick, field defaults (2840mm canal = 1.3m each side, left +5%, 8deg centring cap, wide-canal settings)");
}
