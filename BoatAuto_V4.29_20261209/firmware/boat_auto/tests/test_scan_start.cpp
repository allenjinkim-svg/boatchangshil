// V4.21 as uploaded: AS = 360 spin (turn-test 360 values) recording the front -> middle of the longest open run
// -> 180/90/45 pieces (turn-test values incl. kicks, time based) -> normal start (straight -> PID).
#include "../AutoPilot.h"
#include <cassert>
#include <cstdio>
#include <cmath>
#include <vector>
using namespace boat_auto;
static const int SIDE=(DEFAULT_CANAL_MM-SPAN_DEFAULT_MM)/2;
// Front reading as a function of the hull heading (deg, clockwise from the start heading): open (-1) inside [lo,hi).
struct World{float lo,hi;int wall=900;};
static bool inOpen(float h,const World& w){h=fmodf(h+720,360);return w.lo<=w.hi?(h>=w.lo&&h<w.hi):(h>=w.lo||h<w.hi);}
static uint32_t ticks(AutoPilot& p,uint32_t t,uint32_t until,const World& w,float heading){
  for(;t<until;t+=20){
    if(t%65<20){int f=inOpen(heading,w)?-1:w.wall;int mm[]={SIDE,SIDE,SIDE,SIDE,f};for(int i=0;i<5;++i)p.ingest(i,mm[i],t);}
    p.command("AH",t,true);p.tick(t,true);}
  return t;
}
// Simulates the spin: heading follows 360 x elapsed/turn360 while the turn phase of the 360 runs.
struct Result{int centre,width,samples,plan;std::vector<int> pieces;uint32_t t;};
#include <vector>
static Result scan(World w,int dir=1,const char* extra=nullptr){
  AutoPilot p;p.begin(0);uint32_t t=ticks(p,0,6000,w,0);
  assert(p.command("AU 150 100",t,true)&&p.command("AK 90 3600 800",t,true)&&p.command("AK 180 7000 900",t,true)&&p.command("AK 45 1600 1000",t,true)&&p.command("AK 360 14000 900",t,true));
  assert(p.command("AY 1 1 0",t,true));   // these cases test the V4.21 full-turn mode
  if(extra)assert(p.command(extra,t,true));
  long T=p.snapshot().turnMs[3];
  assert(p.command("AS",t,true)&&p.snapshot().state==SCAN&&p.snapshot().ctrlMode==MODE_SCAN_SPIN);
  uint32_t t0=t;Result r{};
  // spin: heading advances with time in the scan direction
  for(;p.snapshot().state==SCAN&&p.snapshot().ctrlMode==MODE_SCAN_SPIN;){
    float h=dir*360.f*float(t-t0)/float(T);t=ticks(p,t,t+20,w,h);
    auto s=p.snapshot();if(s.ctrlMode==MODE_SCAN_SPIN&&s.turnPhase==0&&t-t0>1000){assert(s.leftUs==(dir>0?1650:1350)&&s.rightUs==(dir>0?1350:1650));}
  }
  auto s=p.snapshot();r.centre=s.scanCenter;r.width=s.scanWidth;r.samples=s.scanSamples;r.plan=s.scanPlan;
  // pieces: record each turn's angle and direction as it starts
  int lastAngle=0,lastPhase=-1;
  while(p.snapshot().state==SCAN){t=ticks(p,t,t+20,w,0);auto q=p.snapshot();
    if(q.ctrlMode==MODE_SCAN_TURN&&q.turnAngle&&q.turnPhase==0&&lastPhase!=0)r.pieces.push_back(q.turnAngle*q.turnDir);
    lastPhase=q.turnAngle?q.turnPhase:-1;(void)lastAngle;}
  assert(p.snapshot().state==CRUISE&&p.snapshot().ctrlMode==MODE_STRAIGHT||p.snapshot().state==CRUISE);
  t=ticks(p,t,t+500,w,0);assert(p.snapshot().ctrlMode==MODE_STRAIGHT); // normal start straight follows
  r.t=t-t0;return r;
}
static bool near(int a,int b,int tol){int d=abs(a-b)%360;if(d>180)d=360-d;return d<=tol;}
int main(){
  { AutoPilot p;p.begin(0);auto s=p.snapshot();
    assert(s.scanStart==1&&s.scanDir==1&&s.scanFarMm==2500&&s.scanMinDeg==40&&s.turnMs[3]==16500&&s.kickMs[3]==900); }
  { // open 100..250 -> centre ~175 -> one 180 clockwise
    Result r=scan({100,250});assert(near(r.centre,175,8)&&r.width>=140&&r.width<=160&&r.samples>=60);
    assert(r.pieces.size()==1&&r.pieces[0]==180);
    // time: 14000+100+900 spin, 300 gap, 7000+100+900 piece, 300 gap
    assert(r.t>=14000+1000+300+8000+300&&r.t<=14000+1000+300+8000+300+800);
  }
  { // open 30..120 -> centre 75 -> 90 clockwise
    Result r=scan({30,120});assert(near(r.centre,75,8));assert(r.pieces.size()==2&&r.pieces[0]==45&&r.pieces[1]==30); // V4.28: 45+30
  }
  { // open 200..300 -> centre 250 = -110 -> 90 ccw then (-20 left) stop
    Result r=scan({200,300});assert(near(r.centre,250,8)&&near(r.plan,-110,8));assert(r.pieces.size()==2&&r.pieces[0]==-90&&r.pieces[1]==-15);
  }
  { // open 300..40 (wraps) -> centre ~350 -> within 22.5 -> no turn
    Result r=scan({300,40});assert(near(r.centre,350,8)&&r.pieces.size()==1&&r.pieces[0]==-15);
  }
  { // open 110..160 -> centre 135 -> 90 + 45 clockwise (within 22.5)
    Result r=scan({110,160});assert(near(r.centre,135,8));assert(r.pieces.size()==2&&r.pieces[0]==90&&r.pieces[1]==45);
  }
  { // counter-clockwise spin (AY 1 -1): the run is found along the spin, plan in clockwise terms
    // world open 100..250 clockwise == heading -100..-250 -> in ccw spin terms 110..260 -> plan cw = -185 -> 180 ccw
    Result r=scan({100,250},-1,"AY 1 -1 0");assert(r.pieces.size()==1&&abs(r.pieces[0])==180);
  }
  { // no open reading / all open / too narrow -> no turn, start anyway
    assert(scan({0,0}).pieces.empty());                 // never open
    assert(scan({0,360}).pieces.empty());               // always open
    Result r=scan({90,110});assert(r.width<40&&r.pieces.empty()&&r.centre==-1);
  }
  { // far wall counts as open (> scanFar), near wall not
    World w{100,250};w.wall=3000;Result r=scan(w);assert(r.pieces.empty());  // everything "open"
    Result q=scan({100,250},1,"AZ 800 40");assert(q.pieces.empty());          // 900 > 800 -> all open
  }
  { // V4.26: readings in the first skipMs (default 200) of the spin are not recorded; AZ 2 or 3 values
    AutoPilot p;p.begin(0);assert(p.snapshot().scanSkipMs==200);
    assert(p.command("AZ 2500 40 500",0,true)&&p.snapshot().scanSkipMs==500&&p.command("AZ 2500 40",0,true)&&p.snapshot().scanSkipMs==500);
    assert(!p.command("AZ 2500 40 -1",0,true)&&!p.command("AZ 2500 40 5001",0,true));
    World w{100,250};uint32_t t=ticks(p,0,6000,w,0);assert(p.command("AZ 2500 40 0",t,true)&&p.command("AS",t,true));
    t=ticks(p,t,t+1000,w,0);int n0=p.snapshot().scanSamples;(void)n0;
    AutoPilot a;a.begin(0);t=ticks(a,0,6000,w,0);a.command("AK 360 2000 0",t,true);a.command("AZ 2500 40 0",t,true);a.command("AS",t,true);
    while(a.snapshot().state==SCAN&&a.snapshot().ctrlMode==MODE_SCAN_SPIN)t=ticks(a,t,t+20,w,0);int all=a.snapshot().scanSamples;
    AutoPilot b;b.begin(0);t=ticks(b,0,6000,w,0);b.command("AK 360 2000 0",t,true);b.command("AZ 2500 40 500",t,true);b.command("AS",t,true);
    while(b.snapshot().state==SCAN&&b.snapshot().ctrlMode==MODE_SCAN_SPIN)t=ticks(b,t,t+20,w,0);int skipped=b.snapshot().scanSamples;
    assert(all>=28&&all-skipped>=6&&all-skipped<=9);               // 500ms of ~65ms readings = 7-8 fewer
  }
  { // V4.28 real-time (default): follow an open run to its end (3 blocked readings), stop, turn back to its middle
    AutoPilot d;d.begin(0);auto s0=d.snapshot();assert(s0.scanRt==1&&s0.scanConfirm==3&&s0.startStraightMs==1000&&s0.turnMs[4]==900&&s0.turnMs[5]==1600);
    struct RT{int centre,width,plan,stopA;std::vector<int> pieces;bool cruise;};
    auto rt=[&](std::vector<World> ws)->RT{   // open where any world says open
      auto f=[&](float h){for(auto& w:ws)if(inOpen(h,w))return true;return false;};
      AutoPilot p;p.begin(0);World none{0,0};uint32_t t=ticks(p,0,6000,none,0);
      assert(p.command("AU 150 100",t,true)&&p.command("AK 360 14000 900",t,true)&&p.command("AS",t,true));uint32_t t0=t;
      RT r{};int lastPhase=-1;
      while(p.snapshot().state==SCAN){auto s=p.snapshot();
        float h=s.ctrlMode==MODE_SCAN_SPIN&&s.turnPhase==0?360.f*float(t-t0)/14000.f:0;
        for(uint32_t u=t;u<t+20;u+=20){if(u%65<20){int mm[]={SIDE,SIDE,SIDE,SIDE,f(h)?-1:900};for(int i=0;i<5;++i)p.ingest(i,mm[i],u);}p.command("AH",u,true);p.tick(u,true);}
        t+=20;auto q=p.snapshot();
        if(q.ctrlMode==MODE_SCAN_TURN&&q.turnAngle&&q.turnPhase==0&&lastPhase!=0)r.pieces.push_back(q.turnAngle*q.turnDir);
        lastPhase=q.turnAngle?q.turnPhase:-1;}
      auto e=p.snapshot();r.centre=e.scanCenter;r.width=e.scanWidth;r.plan=e.scanPlan;r.stopA=e.scanStopAngle;r.cruise=e.state==CRUISE;return r;};
    auto sum=[](const std::vector<int>& v){int x=0;for(int a:v)x+=a;return x;};
    RT a=rt({{100,250}});   // closes at 250 -> stop ~255, middle 175 -> back ~-80 with 45 + 30
    assert(a.cruise&&near(a.centre,175,4)&&a.width>=140&&a.width<=150&&a.stopA>=250&&a.stopA<=262&&a.plan<=-73&&a.plan>=-87);
    assert(abs(sum(a.pieces)-a.plan)<=7&&a.pieces.size()<=3);
    RT b=rt({{40,60},{150,280}});  // 20deg run ignored (min 40), the next one used
    assert(near(b.centre,215,4)&&b.stopA>=280&&b.stopA<=292&&abs(sum(b.pieces)-b.plan)<=7);
    RT c=rt({{300,60}});           // open from the start: not trusted early -> full turn, circular middle ~0 -> no turn
    assert(c.stopA==0&&near(c.centre,0,6)&&c.pieces.empty());
    RT n=rt({{90,110}});           // only a narrow run -> full turn, nothing usable
    assert(n.centre==-1&&n.pieces.empty()&&n.cruise);
    // AX confirm only (2nd value ignored), ranges; AY rt switch
    assert(!d.command("AX 0",0,true)&&!d.command("AX 21",0,true)&&d.command("AX 5",0,true)&&d.command("AX 5 999",0,true)&&d.snapshot().scanConfirm==5);
    assert(!d.command("AY 1 1 2",0,true)&&d.command("AY 1 1 0",0,true)&&d.snapshot().scanRt==0&&d.command("AY 1 -1",0,true)&&d.snapshot().scanRt==0);
    // turn test accepts 15 and 30
    assert(d.command("AK 15 800 500",0,true)&&d.command("AK 30 1500 500",0,true)&&d.snapshot().turnMs[4]==800&&d.snapshot().turnMs[5]==1500);
  }
  { // settings, scan off (AY 0 1) = plain start, link loss mid-spin stops
    AutoPilot p;p.begin(0);assert(!p.command("AY 2 1",0,true)&&!p.command("AY 1 0",0,true)&&!p.command("AZ 200 40",0,true)&&!p.command("AZ 2500 5",0,true));
    assert(p.command("AY 0 1",0,true)&&p.command("AZ 3000 60",0,true)&&p.snapshot().scanStart==0&&p.snapshot().scanFarMm==3000&&p.snapshot().scanMinDeg==60);
    World w{100,250};uint32_t t=ticks(p,0,6000,w,0);assert(p.command("AS",t,true)&&p.snapshot().state==CRUISE);
    AutoPilot q;q.begin(0);t=ticks(q,0,6000,w,0);assert(q.command("AS",t,true));t=ticks(q,t,t+2000,w,0);
    assert(q.snapshot().state==SCAN&&!q.command("AY 0 1",t,true));
    for(uint32_t u=t;u<t+1000;u+=20)q.tick(u,true);assert(q.snapshot().state==FAULT&&q.snapshot().reason==HEARTBEAT&&q.snapshot().leftUs==1500);
    // near readings while spinning never stop it
    AutoPilot n;n.begin(0);t=ticks(n,0,6000,w,0);n.command("AS",t,true);
    for(uint32_t u=t;u<t+1500;u+=20){for(int i=0;i<5;++i)n.ingest(i,50,u);n.command("AH",u,true);n.tick(u,true);}
    assert(n.snapshot().state==SCAN);
  }
  std::puts("PASS: V4.21 360 scan start: longest open front run -> centre -> 180/90/45 pieces with kicks (turn-test values), wrap, ccw, no-run/all-open/narrow = straight, far threshold, AY/AZ, link loss, no near stop while spinning");
}
