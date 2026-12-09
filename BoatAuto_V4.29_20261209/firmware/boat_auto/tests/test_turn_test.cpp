// V4.18 as uploaded: settings.txt defaults (12/08, max 1750, limit 1100..1900) and the turn test "AT angle dir".
#include "../AutoPilot.h"
#include <cassert>
#include <cstdio>
using namespace boat_auto;
static void hb(AutoPilot& p,uint32_t t){p.command("AH",t,true);p.tick(t,true);}
static AutoPilot ready(){AutoPilot p;p.begin(0);for(int i=0;i<5;++i)p.ingest(i,900,6000);hb(p,6000);
  assert(p.command("AU 150 100",6000,true)&&p.command("AK 45 600 150",6000,true)&&p.command("AK 90 1200 200",6000,true)&&p.command("AK 180 2400 250",6000,true));return p;} // V4.18 test timings
// Runs a test from t0; records the left/right command at a time inside each phase.
struct Seen{int l0,r0,lg,rg,lk,rk;uint32_t idleAt;};
static Seen run(AutoPilot& p,int angle,int dir,uint32_t t0,long turn,long kick){
  char cmd[20];snprintf(cmd,sizeof cmd,"AT %d %d",angle,dir);assert(p.command(cmd,t0,true));assert(p.snapshot().state==TURNTEST);
  Seen s{};s.idleAt=0;
  for(uint32_t t=t0+20;t<=t0+turn+100+kick+200;t+=20){hb(p,t);auto n=p.snapshot();
    if(t==t0+turn-40){s.l0=n.leftUs;s.r0=n.rightUs;assert(n.turnPhase==0&&n.turnAngle==angle&&n.turnDir==dir);}
    if(t==t0+turn+60){s.lg=n.leftUs;s.rg=n.rightUs;}
    if(kick>=120&&!s.lk&&t>=t0+turn+100+kick-30){s.lk=n.leftUs;s.rk=n.rightUs;assert(n.turnPhase==2);}
    if(!s.idleAt&&n.state==IDLE)s.idleAt=t;}
  return s;
}
int main(){
  { // defaults = settings.txt (12/08), max 1750; output limit 1100..1900
    AutoPilot p;p.begin(0);auto s=p.snapshot();
    assert(s.canalMm==2100&&s.stopMm==1000&&s.brakeMs==1000&&s.leftBaseMm==180&&s.rightBaseMm==180&&s.boatSpanMm==140);
    assert(s.kp==168&&s.ki==90&&s.kd==220&&s.deadUs==60&&s.speedBase==1600&&s.speedMax==1750);
    static_assert(MAX_US==1900&&TEST_MIN_US==1100&&TEST_MAX_US==1900&&MANUAL_MIN_US==1100&&MANUAL_MAX_US==1900&&TURN_US_MAX==400,"limits");
    assert(s.leftTrimPct==5&&s.startStraightMs==1000&&s.sonarGrouped==1&&s.centerDeg==12&&s.fallback==1&&s.minFilter==1);
    assert(s.turnUs==100&&s.turnMs[0]==2300&&s.turnMs[1]==4700&&s.turnMs[2]==9000&&s.turnMs[3]==16500&&s.kickMs[0]==1000&&s.kickMs[1]==1000&&s.kickMs[2]==1000&&s.kickMs[3]==900 /*V4.22 water values*/);
  }
  { // 90 clockwise: left fwd / right back, 100ms neutral, kick reversed, then IDLE. No left trim.
    AutoPilot p=ready();Seen s=run(p,90,1,6100,1200,200);
    assert(s.l0==1650&&s.r0==1350&&s.lg==1500&&s.rg==1500&&s.lk<1400&&s.rk>1600); // kick ramps up (motor smoothing)
    assert(s.idleAt>=6100+1200+100+200&&s.idleAt<=6100+1200+100+200+40);
    assert(p.snapshot().leftUs==1500&&p.snapshot().rightUs==1500&&p.snapshot().turnAngle==0);
  }
  { // 180 counter-clockwise: left back / right fwd, kick opposite
    AutoPilot p=ready();Seen s=run(p,180,-1,6100,2400,250);
    assert(s.l0==1350&&s.r0==1650&&s.lk>1600&&s.rk<1400);
  }
  { // V4.22: 45 spins in place like the others (cw = left fwd / right back), kick reversed
    AutoPilot p=ready();Seen s=run(p,45,1,6100,600,150);
    assert(s.l0==1650&&s.r0==1350&&s.lk<1400&&s.rk>1600);
    AutoPilot q=ready();s=run(q,45,-1,6100,600,150);
    assert(s.l0==1350&&s.r0==1650&&s.lk>1600&&s.rk<1400);
  }
  { // V4.20: 360 spin (default 14000+900) and the opened time limits (turn 60000, kick 10000)
    AutoPilot p;p.begin(0);auto d=p.snapshot();assert(d.turnMs[3]==16500&&d.kickMs[3]==900);
    p=ready();assert(p.command("AK 360 1500 300",6050,true));Seen s=run(p,360,-1,6100,1500,300);
    assert(s.l0==1350&&s.r0==1650&&s.lk>1600&&s.rk<1400);
    assert(p.command("AK 360 60000 10000",7000,true)&&p.command("AK 360 600000 20000",7000,true)&&!p.command("AK 360 -1 0",7000,true)&&!p.command("AK 90 1000 -1",7000,true));
    assert(p.command("AK 360 60000 10000",7000,true));
    assert(p.snapshot().turnMs[3]==60000&&p.snapshot().kickMs[3]==10000&&!p.command("AT 270 1",7000,true));
    hb(p,8300);assert(p.command("AT 360 1",8300,true)&&p.snapshot().turnAngle==360);
  }
  { // V4.25 reverse-side factor: only the motor running backwards is scaled, kick included; AU 1 or 2 values
    AutoPilot p;p.begin(0);assert(p.snapshot().turnRevPct==115);
    p=ready();assert(p.command("AU 100 100",6040,true));assert(p.command("AU 100 130",6050,true)&&p.snapshot().turnUs==100&&p.snapshot().turnRevPct==130);
    Seen s=run(p,90,1,6100,1200,200);assert(s.l0==1600&&s.r0==1370&&s.lk<1400&&s.rk>1560);  // cw: right back x1.3
    AutoPilot q=ready();assert(q.command("AU 100 130",6050,true));s=run(q,90,-1,6100,1200,200);assert(s.l0==1370&&s.r0==1600);
    assert(q.command("AU 120",9000,true)&&q.snapshot().turnRevPct==130);           // one value keeps the factor
    assert(!q.command("AU 100 49",9000,true)&&!q.command("AU 100 301",9000,true)&&!q.command("AU 100 130 1",9000,true));
    AutoPilot w=ready();assert(w.command("AU 300 200",6050,true));s=run(w,90,1,6100,1200,200);assert(s.l0==1800&&s.r0==1100); // clipped at 1100
  }
  { // AU / AK runtime values, ranges, neutral only; kick 0 = stop right after the turn
    AutoPilot p=ready();
    assert(!p.command("AU 60",6050,true)&&!p.command("AU 401",6050,true)&&p.command("AU 400",6050,true)&&p.command("AU 120",6050,true));
    assert(!p.command("AK 60 500 100",6050,true)&&p.command("AK 90 0 100",6050,true)&&p.command("AK 90 500 99999",6050,true));
    assert(!p.command("AK 90 500",6050,true)&&!p.command("AK 90 500 100 1",6050,true)&&p.command("AK 90 500 0",6050,true));
    assert(p.snapshot().turnUs==120&&p.snapshot().turnMs[1]==500&&p.snapshot().kickMs[1]==0);
    Seen s=run(p,90,1,6100,500,0);assert(s.l0==1620&&s.r0==1380&&s.idleAt>=6600&&s.idleAt<=6640);
    assert(!p.command("AT 60 1",7000,true)&&!p.command("AT 90 0",7000,true)&&!p.command("AT 90",7000,true));
    assert(p.command("AT 90 1",7000,true)&&!p.command("AU 150",7020,true)&&!p.command("AK 45 600 150",7020,true));
    assert(!p.command("AS",7020,true));                        // not while turning
    p.command("AE",7040,true);assert(p.snapshot().state==STOP&&p.snapshot().leftUs==1500);
    // strength must stay above the deadband
    AutoPilot z=ready();assert(z.command("Z 150",6050,true)&&!z.command("AT 90 1",6060,true));
  }
  { // wider limits: S up to 1900, T/J down to 1100 (reverse same as forward), output clipped at 1900/1100
    AutoPilot p=ready();assert(p.command("S 1600 1900",6050,true)&&!p.command("S 1600 1901",6050,true));
    assert(p.command("T 1900 1100",6060,true));for(uint32_t t=6080;t<=6900;t+=20)hb(p,t);
    assert(p.snapshot().leftUs==1900&&p.snapshot().rightUs==1100);
    AutoPilot j=ready();assert(!j.command("J 1099 1500",6050,true)&&j.command("J 1100 1900",6050,true));
    assert(!j.command("T 1901 1500",6060,true));
  }
  { // heartbeat loss and a near wall: link loss stops, near wall does not (tuning beside a wall)
    AutoPilot p=ready();assert(p.command("AT 180 1",6100,true));
    for(uint32_t t=6120;t<=6600;t+=20){p.ingest(0,60,t);p.ingest(4,60,t);hb(p,t);}
    assert(p.snapshot().state==TURNTEST);
    for(uint32_t t=6620;t<=7500;t+=20)p.tick(t,true);          // no AH
    assert(p.snapshot().state==FAULT&&p.snapshot().reason==HEARTBEAT&&p.snapshot().leftUs==1500);
    AutoPilot q=ready();assert(q.command("AT 90 1",6100,true));q.tick(6120,false);assert(q.snapshot().reason==BLELOST);
  }
  std::puts("PASS: V4.18 settings.txt defaults (max 1750, limit 1100..1900 both ways), turn test AT 45/90/180 cw/ccw, 100ms gap + kick, AU/AK ranges, stops");
}
