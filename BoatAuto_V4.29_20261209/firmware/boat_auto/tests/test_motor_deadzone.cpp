#include "Scenario.h"
#include <cmath>
#include <cstdio>
#include <initializer_list>
using namespace boat_auto;
using namespace scenario;
static uint32_t searchPulse(AutoPilot& p) {
  uint32_t t=search(p,6000,900,150,900,150,300);
  for(uint32_t dt=100;dt<=1100;dt+=100)feed(p,t+dt,900,150,900,150,300);
  assert(p.snapshot().state==SEARCH);neutral(p);return t+1100;
}

int main() {
  // Physical deadzone requirement: neither side may start inside +/-100us.
  for(int target=-100;target<=100;++target) {
    Motor motor;
    for(uint32_t t=20;t<=400;t+=20)motor.update(float(target),.02f,t);
    assert(motor.offset==0);
  }
  for(int sign:{-1,1}) {
    Motor motor;motor.update(float(sign*160),.02f,20);
    assert(motor.offset==sign*100);
    for(uint32_t t=40;t<=1000;t+=20)motor.update(float(sign*160),.02f,t);
    assert(std::fabs(motor.offset-sign*160)<.1f);
    // A reversal must reach true neutral and remain there for at least200ms.
    uint32_t neutralAt=0;
    for(uint32_t t=1020;t<=1600;t+=20) {
      motor.update(float(-sign*160),.02f,t);
      assert(sign*motor.offset>=0);
      if(motor.offset==0){neutralAt=t;break;}
    }
    assert(neutralAt);
    motor.update(float(-sign*160),.02f,neutralAt+199);assert(motor.offset==0);
    motor.update(float(-sign*160),.02f,neutralAt+200);assert(motor.offset==-sign*100);
  }

  AutoPilot search;uint32_t pulseAt=searchPulse(search);
  for(uint32_t dt=20;dt<=680;dt+=20) {
    feed(search,pulseAt+dt,900,150,900,150,300);
    auto s=search.snapshot();assert(s.state==SEARCH&&s.leftUs>=1600&&s.rightUs<=1400);
    // This explicitly covers the old350ms cutoff: it must still be rotating.
    if(dt>=400)assert(s.leftUs>=1659&&s.rightUs<=1341);
  }
  feed(search,pulseAt+700,900,150,900,150,300);neutral(search);
  assert(search.snapshot().state==SEARCH);

  AutoPilot stopped;pulseAt=searchPulse(stopped);
  feed(stopped,pulseAt+20,900,150,900,150,300);
  assert(stopped.command("AE",pulseAt+21,true));neutral(stopped);
  feed(stopped,pulseAt+40,900,150,900,150,300);neutral(stopped);
  assert(stopped.snapshot().state==STOP);

  // Small alignment error still needs a meaningful margin above the deadzone.
  AutoPilot align;uint32_t t=scenario::align(align);
  for(uint32_t dt=20;dt<=800;dt+=20)feed(align,t+dt,474,466,466,474);
  auto a=align.snapshot();assert(a.state==ALIGN&&a.leftUs<=1360&&a.rightUs>=1640);

  // At401mm the approach base is near its minimum. Strong steering must not
  // silently zero its slower motor when the target falls into the new deadzone.
  AutoPilot approach;t=cruise(approach);
  for(uint32_t dt=20;dt<=1600;dt+=20) {
    feed(approach,t+dt,486,454,454,486,401);
    auto s=approach.snapshot();assert(s.state==CRUISE);
    assert(s.leftUs>=1600&&s.rightUs>=1600&&s.leftUs<=1780&&s.rightUs<=1780);
  }
  auto s=approach.snapshot();assert(s.leftUs==1610&&s.rightUs>=1670); // V4.1 gains: D=-150*0.31rad
  approach.ingest(4,400,t+1601);assert(approach.snapshot().state==DONE);neutral(approach);
  std::puts("PASS: +/-100us deadzone, start/reversal hold,700ms search and immediate stop, alignment margin and low-base steering floor");
}
