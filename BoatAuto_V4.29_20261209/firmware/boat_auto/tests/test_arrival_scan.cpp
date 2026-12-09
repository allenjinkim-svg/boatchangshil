// V4.29 as uploaded: after the arrival brake a full 360; an open run ahead (+-120deg) -> turn there, go on; else DONE.
#include "../AutoPilot.h"
#include <cassert>
#include <cstdio>
#include <cmath>
#include <vector>
using namespace boat_auto;
static const int SIDE=(DEFAULT_CANAL_MM-SPAN_DEFAULT_MM)/2;
struct Arc{float lo,hi;};
static bool openAt(float h,const std::vector<Arc>& arcs){h=fmodf(h+720,360);
  for(auto& a:arcs){bool in=a.lo<=a.hi?(h>=a.lo&&h<a.hi):(h>=a.lo||h<a.hi);if(in)return true;}return false;}
struct Out{int state,decision,count,centre,plan;std::vector<int> pieces;};
// Cruise straight, front far, then a wall at 90cm -> brake -> (scan with the given open arcs) -> result.
static Out arriveOnce(AutoPilot& p,uint32_t& t,const std::vector<Arc>& arcs){
  auto feed=[&](int front,uint32_t until){for(;t<until;t+=20){if(t%65<20){int mm[]={SIDE,SIDE,SIDE,SIDE,front};for(int i=0;i<5;++i)p.ingest(i,mm[i],t);}p.command("AH",t,true);p.tick(t,true);}};
  feed(3000,t+1500);assert(p.snapshot().state==CRUISE);
  feed(900,t+300);assert(p.snapshot().state==BRAKE);
  while(p.snapshot().state==BRAKE)feed(900,t+20);    // brake 1s; the spin starts right after it
  Out o{};auto s=p.snapshot();
  if(s.state!=SCAN){o.state=s.state;o.decision=s.arriveDecision;o.count=s.arriveCount;return o;}
  uint32_t t0=t;long T=s.turnMs[3];int lastPhase=-1;
  while(p.snapshot().state==SCAN){auto q=p.snapshot();
    float h=q.ctrlMode==MODE_SCAN_SPIN&&q.turnPhase==0?360.f*float(t-t0)/float(T):0;
    feed(openAt(h,arcs)?-1:900,t+20);auto r=p.snapshot();
    if(r.ctrlMode==MODE_SCAN_TURN&&r.turnAngle&&r.turnPhase==0&&lastPhase!=0)o.pieces.push_back(r.turnAngle*r.turnDir);
    lastPhase=r.turnAngle?r.turnPhase:-1;}
  s=p.snapshot();o.state=s.state;o.decision=s.arriveDecision;o.count=s.arriveCount;o.centre=s.scanCenter;o.plan=s.scanPlan;return o;
}
static AutoPilot cruising(uint32_t& t,const char* extra=nullptr){
  AutoPilot p;p.begin(0);t=0;
  for(;t<6000;t+=20){if(t%65<20){int mm[]={SIDE,SIDE,SIDE,SIDE,3000};for(int i=0;i<5;++i)p.ingest(i,mm[i],t);}p.command("AH",t,true);p.tick(t,true);}
  assert(p.command("AY 0 1",t,true)&&p.command("AU 150 100",t,true)&&p.command("AK 360 14000 900",t,true));   // plain start, fixed turn values
  if(extra)assert(p.command(extra,t,true));
  assert(p.command("AS",t,true)&&p.snapshot().state==CRUISE);return p;
}
static int sum(const std::vector<int>& v){int s=0;for(int a:v)s+=a;return s;}
int main(){
  { AutoPilot d;d.begin(0);auto s=d.snapshot();assert(s.arriveScan==1&&s.arriveFwdDeg==120&&s.arriveMax==3&&s.arriveCount==0&&s.arriveDecision==0); }
  { // dead end: only the way back (150..210) is open -> DONE
    uint32_t t;AutoPilot p=cruising(t);Out o=arriveOnce(p,t,{{150,210}});
    assert(o.state==DONE&&o.decision==2&&o.count==1&&o.centre==-1&&o.pieces.empty()&&p.snapshot().reason==END&&p.snapshot().leftUs==1500);
  }
  { // small box ahead: open to the front-right 30..90 (and behind) -> turn ~60 cw (45+15), straight 1s, PID again
    uint32_t t;AutoPilot p=cruising(t);Out o=arriveOnce(p,t,{{30,90},{150,210}});
    assert(o.state==CRUISE&&o.decision==1&&o.count==1&&std::abs(o.plan-60)<=6&&std::abs(sum(o.pieces)-o.plan)<=7);
    assert(p.snapshot().ctrlMode==MODE_STRAIGHT||p.snapshot().ctrlMode==MODE_NONE);
  }
  { // two openings ahead: the wider one wins (left -80..-20 is 60deg, right 20..50 is 30deg)
    uint32_t t;AutoPilot p=cruising(t);Out o=arriveOnce(p,t,{{280,340},{20,50},{150,210}});
    assert(o.state==CRUISE&&std::abs(o.plan+50)<=6&&o.plan<0);
  }
  { // only a narrow gap (< min 40) and the way back -> DONE
    uint32_t t;AutoPilot p=cruising(t);Out o=arriveOnce(p,t,{{40,60},{150,210}});assert(o.state==DONE&&o.decision==2);
  }
  { // forward limit: an opening at 140 deg is outside +-120 -> DONE; with AV 1 150 3 it is used
    uint32_t t;AutoPilot p=cruising(t);Out o=arriveOnce(p,t,{{115,165},{170,200}});assert(o.state==DONE);
    AutoPilot q=cruising(t,"AV 1 150 3");o=arriveOnce(q,t,{{115,165},{170,200}});assert(o.state==CRUISE&&std::abs(o.plan-140)<=6);
  }
  { // at most 3 checks per run, then a plain stop
    uint32_t t;AutoPilot p=cruising(t);
    for(int k=1;k<=3;++k){Out o=arriveOnce(p,t,{{30,90},{150,210}});assert(o.state==CRUISE&&o.count==k);}
    Out o=arriveOnce(p,t,{{30,90},{150,210}});assert(o.state==DONE&&o.count==3);
  }
  { // off: plain stop; ranges; AS resets the count
    uint32_t t;AutoPilot p=cruising(t,"AV 0 120 3");Out o=arriveOnce(p,t,{{30,90}});assert(o.state==DONE&&o.count==0);
    AutoPilot d;d.begin(0);assert(!d.command("AV 2 120 3",0,true)&&!d.command("AV 1 9 3",0,true)&&!d.command("AV 1 181 3",0,true)&&!d.command("AV 1 120 11",0,true)&&!d.command("AV 1 120",0,true));
    assert(d.command("AV 1 90 0",0,true)&&d.snapshot().arriveFwdDeg==90&&d.snapshot().arriveMax==0);
  }
  std::puts("PASS: V4.29 arrival 360: dead end -> DONE, box -> turn to the widest forward opening (180/90/45/30/15) -> go on, +-fwd limit, narrow gap ignored, max checks, AV off/ranges");
}
