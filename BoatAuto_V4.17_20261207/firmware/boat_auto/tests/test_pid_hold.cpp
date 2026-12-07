// Default V4.1 build (BOAT_CAL_ROTATE=0): calibration observes a hand-placed hull and
// never drives the motors; cruise uses the wall-following PID.
#include "../AutoPilot.h"
#include <cassert>
#include <cmath>
#include <cstdio>
#include <algorithm>
using namespace boat_auto;
static_assert(!CAL_ROTATE,"compile without -DBOAT_CAL_ROTATE=1");
static constexpr double PI=3.14159265358979323846;

static void feed(AutoPilot& p,uint32_t t,int lf,int lr,int rf,int rr,int front,bool hb=true){
  int mm[]={lf,lr,rf,rr,front};for(int i=0;i<5;++i)p.ingest(i,mm[i],t);
  if(hb)p.command("AH",t,true);p.tick(t,true);
}
static bool neutral(const AutoPilot& p){auto s=p.snapshot();return s.leftUs==1500&&s.rightUs==1500;}
// Runs AC, then 325ms frames, returns final state. Motors must stay neutral throughout.
static int calibrate(AutoPilot& p,int lf,int lr,int rf,int rr,int front,uint32_t& t,uint32_t span=12000){
  p.begin(0);t=6000;feed(p,t,lf,lr,rf,rr,front);
  if(!p.command("AC",t,true))return -1;
  for(uint32_t end=t+span;t<end;){t+=65;feed(p,t,lf,lr,rf,rr,front);assert(neutral(p));
    int s=p.snapshot().state;if(s==READY||s==FAULT)return s;}
  return p.snapshot().state;
}

// Ideal straight canal with ray-cast sonar, deterministic noise and asymmetric thrust.
struct World {
  double x=900,y=0,yaw=0,rate=0,speed=0,length=6500,leftGain=1;unsigned noise=1;
  int distance(int i){
    double bx=i==4?400:((i==0||i==2)?50:-50),by=i<2?-120:(i<4?120:0);
    double px=x+bx*std::cos(yaw)-by*std::sin(yaw),py=y+bx*std::sin(yaw)+by*std::cos(yaw);
    double a=yaw+(i<2?-PI/2:(i<4?PI/2:0)),dx=std::cos(a),dy=std::sin(a),best=1e9;
    if(std::fabs(dx)>1e-6)for(double w:{0.,length}){double d=(w-px)/dx,h=py+d*dy;if(d>=0&&std::fabs(h)<=590)best=std::min(best,d);}
    if(std::fabs(dy)>1e-6)for(double w:{-590.,590.}){double d=(w-py)/dy,h=px+d*dx;if(d>=0&&h>=0&&h<=length)best=std::min(best,d);}
    noise=noise*1103515245u+12345u;best+=double(int((noise>>16)%11)-5); // +-5mm
    return best>=20&&best<=4000?int(std::lround(best)):-1;
  }
  void step(int left,int right,double dt){
    auto f=[](double u){return std::copysign(std::max(0.,std::fabs(u)-100.),u);};
    double l=leftGain*f(left-1500),r=f(right-1500);
    rate+=(.004*(l-r)-rate)*dt/.15;speed+=(.9*(l+r)-speed)*dt/.4;
    yaw+=rate*dt;x+=speed*std::cos(yaw)*dt;y+=speed*std::sin(yaw)*dt;
  }
};
struct RunResult{bool done;double maxAbsY,meanAbsYLate,finalI;};
static RunResult run(double leftGain,const char* gains,double y0,double yawDeg){
  AutoPilot p;p.begin(0);World w;w.leftGain=leftGain;w.y=y0;w.yaw=yawDeg*PI/180;
  for(int i=0;i<5;++i)p.ingest(i,w.distance(i),6000);
  p.command("AH",6000,true);if(gains)assert(p.command(gains,6000,true));
  uint32_t sample=6000;unsigned ch=0;bool started=false;double maxY=0,sumY=0;int nY=0;
  for(uint32_t t=6000;t<200000;t+=5){
    if(t>=sample){p.ingest(ch,w.distance(ch),t);ch=(ch+1)%5;sample+=65;}
    if(t%200==0)p.command("AH",t,true);
    if(t%20==0)p.tick(t,true);
    auto s=p.snapshot();
    if(!started&&t>=6400){if(!p.command("AS",t,true)){std::printf("direct AS rejected reason%d\n",p.snapshot().reason);return{false,0,0,0};}started=true;}
    if(s.state==FAULT||s.state==STOP){std::printf("fault reason%d x%.0f y%.0f yaw%.1f\n",s.reason,w.x,w.y,w.yaw*180/PI);return{false,0,0,0};}
    if(s.state==DONE)return{true,maxY,nY?sumY/nY:0,0};
    if(started){maxY=std::max(maxY,std::fabs(w.y));if(w.x>3500){sumY+=std::fabs(w.y);++nY;}}
    w.step(s.leftUs,s.rightUs,.005);
  }
  return{false,maxY,0,0};
}

int main(){
  uint32_t t;
  // 1) Straight, front open/far: READY without any motor output.
  {AutoPilot p;assert(calibrate(p,470,470,470,470,1500,t)==READY);auto s=p.snapshot();
   assert(s.calibrated&&s.frontChecked&&neutral(p));}
  {AutoPilot p;assert(calibrate(p,470,470,470,470,-1,t)==READY);}
  // 2) Sideways (90deg), backward (near front wall) or >8deg skew: no rotation, FAULT EXITNOTFOUND after 10s.
  {AutoPilot p;assert(calibrate(p,900,150,900,150,300,t)==FAULT&&p.snapshot().reason==EXITNOTFOUND);}
  {AutoPilot p;assert(calibrate(p,470,470,470,470,300,t)==FAULT&&p.snapshot().reason==EXITNOTFOUND);}
  {AutoPilot p;assert(calibrate(p,495,445,445,495,1500,t)==FAULT);} // ~14deg
  // 3) READY never moves by itself; AS starts forward.
  {AutoPilot p;calibrate(p,470,470,470,470,1500,t);
   for(int j=0;j<30;++j){t+=65;feed(p,t,470,470,470,470,1500);assert(p.snapshot().state==READY&&neutral(p));}
   assert(p.command("AS",t,true));for(int j=0;j<10;++j){t+=65;feed(p,t,470,470,470,470,1500);}
   auto s=p.snapshot();assert(s.state==CRUISE&&s.leftUs>1600&&s.rightUs>1600&&std::abs(s.leftUs-s.rightUs)<=2);}
  // 4) PID signs. Right of centre -> right motor faster (turn left); clockwise heading -> turn left.
  {AutoPilot p;calibrate(p,520,520,420,420,1500,t);assert(p.command("AS",t,true));
   for(int j=0;j<15;++j){t+=65;feed(p,t,520,520,420,420,1500);}
   auto s=p.snapshot();assert(s.pUs<0&&s.dUs==0&&s.iUs<0&&s.leftUs<s.rightUs);}
  {AutoPilot p;calibrate(p,470,470,470,470,1500,t);assert(p.command("AS",t,true));
   for(int j=0;j<15;++j){t+=65;feed(p,t,488,452,452,488,1500);}
   auto s=p.snapshot();assert(s.dUs<0&&s.leftUs<s.rightUs&&s.state==CRUISE);}
  // 5) Integral is bounded and cleared by stop.
  {AutoPilot p;calibrate(p,520,520,420,420,1500,t);assert(p.command("AS",t,true));
   for(int j=0;j<300;++j){t+=65;feed(p,t,520,520,420,420,1500);}
   auto s=p.snapshot();assert(s.iUs<=-39&&s.iUs>=-40);
   int diff=s.rightUs-s.leftUs;assert(diff>0&&diff<=2*int(CORRECTION_LIMIT_US));
   p.command("AE",t,true);s=p.snapshot();assert(s.iUs==0&&neutral(p));}
  // 6) Gains: only while neutral, range checked, kept across AC.
  {AutoPilot p;p.begin(0);assert(p.command("P 600 100 400",10,true));auto s=p.snapshot();assert(s.kp==600&&s.ki==100&&s.kd==400);
   assert(!p.command("P 600 100",10,true)&&!p.command("P 4000 0 0",10,true)&&!p.command("P 1 2 3 4",10,true));
   AutoPilot q;calibrate(q,470,470,470,470,1500,t);assert(q.command("P 0 0 0",t,true)&&q.snapshot().calibrated);
   assert(q.command("AS",t,true));assert(!q.command("P 430 150 300",t,true));
   for(int j=0;j<15;++j){t+=65;feed(q,t,520,520,420,420,1500);}assert(q.snapshot().leftUs==q.snapshot().rightUs);}
  // 8) Propeller test "T left right": BLE+heartbeat required, no sensors, bounded 1.5s, stops on AE/link loss.
  {AutoPilot p;p.begin(0);p.command("AH",100,true);assert(!p.command("T 1650 1650",100,true)); // boot hold
   p.command("AH",6000,true);assert(!p.command("T 1650 1650",6000,false));
   assert(!p.command("T 1750 1650",6000,true)&&!p.command("T 1650",6000,true));
   assert(p.command("T 1650 1350",6000,true)&&p.snapshot().state==TEST);
   for(uint32_t t2=6020;t2<=6400;t2+=20){p.command("AH",t2,true);p.tick(t2,true);}
   auto s=p.snapshot();assert(s.leftUs>=1640&&s.rightUs<=1360);
   for(uint32_t t2=6420;t2<=7520;t2+=20){p.command("AH",t2,true);p.tick(t2,true);}
   s=p.snapshot();assert(s.state==IDLE&&s.leftUs==1500&&s.rightUs==1500);
   assert(p.command("T 1620 1620",7600,true));p.command("AH",7700,true);p.tick(7700,true);p.command("AE",7710,true);
   assert(p.snapshot().state==STOP&&neutral(p));
   assert(p.command("T 1620 1620",7800,true));p.tick(7820,false);assert(p.snapshot().state==FAULT&&p.snapshot().reason==BLELOST&&neutral(p));
   assert(p.command("T 1620 1620",7900,true));p.tick(8700,true);assert(p.snapshot().reason==HEARTBEAT&&neutral(p));}
  {AutoPilot q;calibrate(q,470,470,470,470,1500,t);assert(q.command("AS",t,true));assert(!q.command("T 1600 1600",t,true));}
  // 9) Direct start (no calibration): any neutral state after boot hold, safety checks kept.
  {AutoPilot p;p.begin(0);feed(p,1000,470,470,470,470,1500);assert(!p.command("AS",1000,true)); // boot hold
   feed(p,6000,470,470,470,470,1500);assert(p.snapshot().state==IDLE&&p.command("AS",6000,true)&&p.snapshot().state==CRUISE);
   p.ingest(4,1500,6030);p.ingest(4,400,6065);assert(p.snapshot().state==DONE&&neutral(p));
   feed(p,6100,470,470,470,470,1500);assert(p.command("AS",6100,true)); // again after DONE, no AC
   p.command("AE",6120,true);feed(p,6200,470,470,470,470,1500);assert(p.command("AS",6200,true));}
  // V4.3 start-then-observe: heading, geometry and missing sides no longer block AS.
  {AutoPilot p;p.begin(0);feed(p,6000,495,445,445,495,1500);assert(p.command("AS",6000,true));} // ~14deg
  {AutoPilot p;p.begin(0);feed(p,6000,900,900,900,900,1500);assert(p.command("AS",6000,true));}
  {AutoPilot p;p.begin(0);feed(p,6000,470,470,470,-1,1500);assert(p.command("AS",6000,true));}
  {AutoPilot p;p.begin(0);feed(p,6000,-1,-1,-1,-1,-1);assert(p.command("AS",6000,true));}
  // V4.4: distances never block the start; only state, boot hold and link do.
  {AutoPilot p;p.begin(0);feed(p,6000,470,470,470,470,350);assert(p.command("AS",6000,true));
   for(int j=1;j<=10;++j)feed(p,6000+j*65,470,470,470,470,350);
   assert(p.snapshot().state==CRUISE);                       // not armed: no instant "arrival"
   feed(p,6800,470,470,470,470,1000);feed(p,6865,470,470,470,470,390);
   assert(p.snapshot().state==DONE&&p.snapshot().reason==END&&neutral(p));}
  {AutoPilot p;p.begin(0);feed(p,6000,470,470,470,470,-1);assert(p.command("AS",6000,true));
   feed(p,6065,470,470,470,470,-1);feed(p,6130,470,470,470,470,380);assert(p.snapshot().state==DONE);} // out-of-range arms
  {AutoPilot p;p.begin(0);feed(p,6000,470,60,470,470,1500);assert(p.command("AS",6000,true));
   feed(p,6065,470,470,470,470,1500);feed(p,6130,470,60,470,470,1500);assert(p.snapshot().state==CRUISE); // single spikes
   feed(p,6195,470,60,470,470,1500);assert(p.snapshot().state==FAULT&&p.snapshot().reason==WALLCLOSE&&neutral(p));}
  {AutoPilot p;p.begin(0);feed(p,6000,470,470,470,470,1500);assert(p.command("AS",6000,true));
   p.ingest(4,60,6010);assert(p.snapshot().state==CRUISE);p.ingest(4,60,6075);assert(p.snapshot().reason==WALLCLOSE);}
  {AutoPilot p;p.begin(0);p.command("AH",100,true);assert(!p.command("AS",100,true));} // boot hold, no sensors needed after
  {AutoPilot p;p.begin(0);feed(p,6000,470,470,470,470,-1);assert(p.command("AS",6000,true));} // front out of range ok
  {AutoPilot p;p.begin(0);feed(p,6000,470,470,470,470,1500,false);assert(!p.command("AS",6000,true));}
  // 10) Control modes while moving.
  auto runFor=[](AutoPilot& p,uint32_t from,uint32_t to,int lf,int lr,int rf,int rr,int f){for(uint32_t t2=from;t2<=to;t2+=65)feed(p,t2,lf,lr,rf,rr,f);};
  {AutoPilot p;p.begin(0);feed(p,6000,470,470,470,470,1500);p.command("AS",6000,true);runFor(p,6065,6700,470,470,470,470,1500);
   assert(p.snapshot().ctrlMode==MODE_BOTH);}
  {AutoPilot p;p.begin(0);feed(p,6000,520,520,-1,-1,1500);p.command("AS",6000,true);runFor(p,6065,8000,520,520,-1,-1,1500);
   auto s=p.snapshot();assert(s.state==CRUISE&&s.ctrlMode==MODE_LEFT&&s.centerMm==50&&s.heading10==0&&s.pUs<0&&s.iUs==0&&s.leftUs<s.rightUs);}
  {AutoPilot p;p.begin(0);feed(p,6000,-1,-1,420,420,1500);p.command("AS",6000,true);runFor(p,6065,8000,-1,-1,420,420,1500);
   auto s=p.snapshot();assert(s.state==CRUISE&&s.ctrlMode==MODE_RIGHT&&s.centerMm==50&&s.leftUs<s.rightUs);}
  {AutoPilot p;p.begin(0);feed(p,6000,-1,-1,-1,-1,-1);p.command("AS",6000,true);runFor(p,6065,8900,-1,-1,-1,-1,-1);
   auto s=p.snapshot();assert(s.state==CRUISE&&s.ctrlMode==MODE_BLIND&&s.leftUs==1650&&s.rightUs==1650&&s.heading10==32767);
   runFor(p,8965,30000,-1,-1,-1,-1,-1);s=p.snapshot();assert(s.state==CRUISE&&s.ctrlMode==MODE_BLIND&&s.leftUs==1650); // V4.5: no blind stop
   p.command("AE",30010,true);assert(p.snapshot().state==STOP&&neutral(p));}
  {AutoPilot p;p.begin(0);feed(p,6000,470,470,470,470,1500);p.command("AS",6000,true); // front tracked, then lost: keep going
   runFor(p,6065,7000,470,470,470,470,1500);assert(p.snapshot().frontTracked);
   runFor(p,7065,12000,470,470,470,470,-1);assert(p.snapshot().state==CRUISE);
   feed(p,12065,470,470,470,470,390);assert(p.snapshot().state==DONE&&neutral(p));}  // arrival still stops
  {AutoPilot p;p.begin(0);feed(p,6000,-1,-1,-1,-1,-1);p.command("AS",6000,true);runFor(p,6065,8500,-1,-1,-1,-1,-1);
   runFor(p,8565,9000,470,470,470,470,-1);runFor(p,9065,11500,-1,-1,-1,-1,-1);
   assert(p.snapshot().state==CRUISE);} // blind timer restarts after walls reappear
  {AutoPilot p;p.begin(0);feed(p,6000,470,470,470,470,1500);p.command("AS",6000,true);
   runFor(p,6065,7000,470,470,470,470,1500);feed(p,7065,470,95,470,470,1500);assert(p.snapshot().state==CRUISE);
   feed(p,7130,470,95,470,470,1500);assert(p.snapshot().state==FAULT&&p.snapshot().reason==WALLCLOSE);}
  {AutoPilot p;p.begin(0);feed(p,6000,470,470,470,470,1500);p.command("AS",6000,true);  // disagreeing sides: nearer wall
   runFor(p,6065,7000,300,300,900,900,1500);assert(p.snapshot().ctrlMode==MODE_LEFT);}
  // 7) Closed loop, ideal canal, +-5mm noise. Left motor 15% weaker than right.
  int cases=0;
  for(double y0:{-100.,0.,100.})for(double yaw:{-3.,0.,3.}){
    RunResult r=run(.85,nullptr,y0,yaw);
    if(!r.done||r.maxAbsY>250){std::printf("closed loop fail y0=%.0f yaw=%.0f max=%.0f\n",y0,yaw,r.maxAbsY);return 1;}
    ++cases;
  }
  RunResult withI=run(.85,nullptr,0,0),noI=run(.85,"P 150 0 150",0,0);
  assert(withI.done&&noI.done);
  std::printf("steady |y| after 3.5m, left 15%% weak: PID %.0fmm, PD only %.0fmm\n",withI.meanAbsYLate,noI.meanAbsYLate);
  assert(withI.meanAbsYLate<noI.meanAbsYLate);
  std::printf("PASS: no blind/front-lost stop, always-start (debounced near-wall, armed arrival), start-then-observe (both/one-wall/blind modes), hold calibration (no motor output), READY waits, propeller test, PID signs/integral/anti-windup/gains, %d closed-loop asymmetric-thrust cases; not physical validation\n",cases);
}
