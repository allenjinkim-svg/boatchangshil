#pragma once
#include <stdint.h>

namespace boat_auto {
struct ControlWait {uint32_t ticks;bool missed;};
// Tick-based periodic pacing with mandatory blocking after deadline overruns.
// The control task is the sole owner. Period and elapsed gaps must fit int32_t.
class ControlPacer {
 public:
  explicit ControlPacer(uint32_t periodTicks):period_(periodTicks?periodTicks:1){}
  void begin(uint32_t now){deadline_=now+period_;}
  ControlWait afterWork(uint32_t now){
    int32_t remaining=int32_t(deadline_-now);
    if(remaining>0){deadline_+=period_;return {uint32_t(remaining),false};}
    // No unbounded catch-up loop: block at least one tick, then restart the cadence.
    deadline_=now+1+period_;
    return {1,true};
  }
 private:
  uint32_t period_,deadline_=0;
};
} //namespace boat_auto
