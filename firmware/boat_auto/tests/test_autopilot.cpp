#include "Scenario.h"
#include <cstdio>
#include <climits>
using namespace boat_auto;
using namespace scenario;
int main(){
  AutoPilot empty;empty.begin(0);empty.command("AH",10,true);
  assert(!empty.command("AS",10,true));assert(!empty.command("AC",10,true));neutral(empty);
  assert(!empty.command("G 799 400",10,true));assert(!empty.command("B 49 100",10,true));
  assert(!empty.command("W 1001",10,true));assert(!empty.command("G 1180 400 junk",10,true));
  // Calibration means active exit search, no prior READY flag, no distance offsets.
  AutoPilot ninety;uint32_t t=search(ninety,6000,900,150,900,150,300);
  assert(!ninety.command("AS",t,true));
  for(int j=1;j<=12;++j){feed(ninety,t+j*100,900,150,900,150,300);assert(ninety.snapshot().state==SEARCH);}
  assert(ninety.snapshot().leftUs>=1600&&ninety.snapshot().rightUs<=1400);
  AutoPilot backward;t=search(backward,6000,470,470,470,470,300);
  feed(backward,t+400,470,470,470,470,300);neutral(backward);
  feed(backward,t+725,470,470,470,470,300);backward.tick(t+745,true);
  assert(backward.snapshot().state==SEARCH&&backward.snapshot().leftUs>=1600);
  // A known parallel but off-center boat keeps its real50mm offset; calibration
  // must not force all sonar values to470 or try to move the hull to the center.
  AutoPilot off;t=ready(off,6000,520,520,420,420);
  assert(off.snapshot().centerMm==50&&off.snapshot().heading10==0);
  for(int j=1;j<=30;++j){feed(off,t+j*100,520,520,420,420);neutral(off);assert(off.snapshot().state==READY);}
  assert(off.command("AS",t+3000,true));assert(off.snapshot().state==CRUISE&&!off.snapshot().calibrated);
  feed(off,t+3020,520,520,420,420);assert(off.snapshot().leftUs>=1600&&off.snapshot().rightUs>=1600);
  // New frames, never controller ticks alone, complete preparation alignment.
  AutoPilot alignment;t=align(alignment);
  for(int j=1;j<=10;++j)alignment.tick(t+j*20,true);assert(alignment.snapshot().state==ALIGN);
  for(int j=1;j<=3;++j)feed(alignment,t+j*325);assert(alignment.snapshot().state==READY);neutral(alignment);
  // Heading signs and active preparation alignment use wall-parallel heading.
  AutoPilot cw;t=align(cw);feed(cw,t+20,488,452,452,488);
  assert(cw.snapshot().heading10>0&&cw.snapshot().leftUs<1500&&cw.snapshot().rightUs>1500);
  // A stopped/failed/completed mission cannot restart without new calibration.
  AutoPilot stopped;t=ready(stopped);stopped.command("AE",t,true);neutral(stopped);
  assert(!stopped.snapshot().calibrated&&!stopped.command("AS",t,true));
  AutoPilot config;t=ready(config);assert(config.command("G 1180 400",t,true)&&config.snapshot().calibrated);
  assert(config.command("B 110 100",t,true)&&!config.snapshot().calibrated&&config.snapshot().state==IDLE);
  assert(!config.command("AS",t,true));
  AutoPilot link;t=ready(link);link.tick(t+20,false);neutral(link);assert(!link.snapshot().calibrated&&!link.command("AS",t+20,true));
  AutoPilot hb;t=ready(hb);feed(hb,t+701,470,470,470,470,1500,false);neutral(hb);assert(!hb.snapshot().calibrated);
  AutoPilot stale;t=ready(stale);stale.command("AH",t+701,true);assert(!stale.command("AS",t+701,true));neutral(stale);
  AutoPilot drift;t=ready(drift);feed(drift,t+20,490,450,450,490);
  assert(!drift.command("AS",t+20,true));neutral(drift);
  AutoPilot rear;t=ready(rear);feed(rear,t+20,470,470,470,470,700);
  assert(!rear.command("AS",t+20,true));neutral(rear);
  // Cruise starts only on AS and stays forward-only under differential steering.
  AutoPilot run;t=cruise(run);
  for(int j=1;j<=30;++j){feed(run,t+j*100,475,465,465,475,1000);auto s=run.snapshot();assert(s.state==CRUISE&&s.leftUs>=1600&&s.rightUs>=1600&&s.leftUs<=1780&&s.rightUs<=1780);}
  assert(!run.command("AC",t+3000,true));assert(!run.command("G 1200 400",t+3000,true));
  run.ingest(4,400,t+3010);assert(run.snapshot().state==DONE&&run.snapshot().reason==END);neutral(run);
  feed(run,t+3020);assert(run.snapshot().state==DONE&&!run.command("AS",t+3020,true));
  // Front lock is acquired only with newCRUISE data <=2m and persists in recovery.
  AutoPilot front;t=cruise(front);assert(front.snapshot().frontTracked);
  feed(front,t+20,490,450,450,490,1500);assert(front.snapshot().state==ALIGN&&front.snapshot().frontTracked);
  feed(front,t+345,490,450,450,490,-1);feed(front,t+670,490,450,450,490,-1);
  feed(front,t+721,490,450,450,490,-1);assert(front.snapshot().state==FAULT&&front.snapshot().reason==FRONTLOST);neutral(front);
  AutoPilot recover;t=cruise(recover);feed(recover,t+20,490,450,450,490,1500);
  for(int j=1;j<=3;++j)feed(recover,t+20+j*325);
  assert(recover.snapshot().state==CRUISE&&!recover.snapshot().calibrated);
  AutoPilot far;t=ready(far,6000,470,470,470,470,-1);
  assert(far.command("AS",t,true));feed(far,t+20,470,470,470,470,-1);
  assert(!far.snapshot().frontTracked);feed(far,t+40,470,470,470,470,3500);assert(!far.snapshot().frontTracked);
  feed(far,t+60,470,470,470,470,1800);assert(far.snapshot().frontTracked);
  // Sensor/heartbeat/link watchdogs and raw close ranges still stop motors.
  AutoPilot side;t=cruise(side);for(int i=1;i<5;++i)side.ingest(i,i==4?1500:470,t+701);
  side.command("AH",t+701,true);side.tick(t+701,true);assert(side.snapshot().reason==SIDELOST);neutral(side);
  AutoPilot close;t=cruise(close);feed(close,t+20,99,470,470,470);assert(close.snapshot().reason==WALLCLOSE);neutral(close);
  AutoPilot raw;t=search(raw);raw.ingest(0,70,t+20);assert(raw.snapshot().reason==WALLCLOSE);neutral(raw);
  AutoPilot ble;t=cruise(ble);ble.tick(t+20,false);assert(ble.snapshot().reason==BLELOST);neutral(ble);
  AutoPilot heart;t=cruise(heart);feed(heart,t+701,470,470,470,470,1500,false);assert(heart.snapshot().reason==HEARTBEAT);neutral(heart);
  AutoPilot geometry;t=cruise(geometry);feed(geometry,t+20,700,700,700,700);assert(geometry.snapshot().reason==GEOMETRY);neutral(geometry);
  AutoPilot timeout;t=align(timeout);feed(timeout,t+20000,488,452,452,488);assert(timeout.snapshot().reason==TIMEOUT);neutral(timeout);
  AutoPilot mission;t=cruise(mission);feed(mission,t+240000);assert(mission.snapshot().reason==TIMEOUT);neutral(mission);
  AutoPilot searchLost;t=search(searchLost);searchLost.ingest(4,300,t+701);searchLost.command("AH",t+701,true);searchLost.tick(t+701,true);
  assert(searchLost.snapshot().reason==SIDELOST);neutral(searchLost);
  AutoPilot searchTimeout;t=search(searchTimeout);feed(searchTimeout,t+120000,900,150,900,150,300);
  assert(searchTimeout.snapshot().reason==EXITNOTFOUND);neutral(searchTimeout);
  // Cached/start/pre-settle samples never confirm exit; require new evidence.
  AutoPilot settle;t=search(settle);feed(settle,t+100);feed(settle,t+300);settle.command("AH",t+600,true);settle.tick(t+600,true);
  assert(settle.snapshot().state==SEARCH);neutral(settle);
  AutoPilot candidate;t=search(candidate);feed(candidate,t+400);
  for(int j=1;j<=3;++j){for(int i=0;i<4;++i)candidate.ingest(i,470,t+400+j*100);candidate.command("AH",t+400+j*100,true);candidate.tick(t+400+j*100,true);}
  assert(candidate.snapshot().state==SEARCH);
  candidate.ingest(4,1500,t+720);candidate.command("AH",t+720,true);candidate.tick(t+720,true);assert(candidate.snapshot().state==SEARCH);
  candidate.ingest(4,1500,t+740);candidate.command("AH",t+740,true);candidate.tick(t+740,true);assert(candidate.snapshot().state==ALIGN);neutral(candidate);
  AutoPilot noecho;t=search(noecho);feed(noecho,t+400,470,470,470,470,-1);
  for(int j=1;j<=4;++j)feed(noecho,t+400+j*100,470,470,470,470,-1);
  assert(noecho.snapshot().state==SEARCH);feed(noecho,t+900,470,470,470,470,-1);assert(noecho.snapshot().state==ALIGN);
  AutoPilot wrap;t=cruise(wrap,UINT_MAX-2000);for(int j=1;j<=20;++j)feed(wrap,t+j*100);assert(wrap.snapshot().state==CRUISE);
  std::puts("PASS: ACsearch/ALIGN/neutralREADY, explicitAScruise, rawgeometry/nooffsets, readinessconsumption/invalidation, freshstart, emergency/watchdogs, candidateevidence, frontlock/recovery, rollover");
}
