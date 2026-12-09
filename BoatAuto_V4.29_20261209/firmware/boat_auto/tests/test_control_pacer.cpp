#include "../ControlPacer.h"
#include <assert.h>
#include <limits.h>
#include <stdio.h>
using namespace boat_auto;
int main(){
  ControlPacer p(20);p.begin(100);
  auto w=p.afterWork(103);assert(w.ticks==17&&!w.missed);
  w=p.afterWork(125);assert(w.ticks==15&&!w.missed);
  w=p.afterWork(160);assert(w.ticks==1&&w.missed); //Exact deadline cannot busy-loop.
  w=p.afterWork(164);assert(w.ticks==17&&!w.missed); //Cadence restarts after mandatory block.
  w=p.afterWork(250);assert(w.ticks==1&&w.missed); //Long overrun never triggers catch-up iterations.
  w=p.afterWork(300);assert(w.ticks==1&&w.missed); //Repeated overload still yields.
  ControlPacer wrap(20);wrap.begin(UINT_MAX-10);w=wrap.afterWork(UINT_MAX-5);assert(w.ticks==15&&!w.missed);
  w=wrap.afterWork(11);assert(w.ticks==18&&!w.missed);
  w=wrap.afterWork(49);assert(w.ticks==1&&w.missed);
  ControlPacer zero(0);zero.begin(0);w=zero.afterWork(0);assert(w.ticks==1&&!w.missed);
  //Every result blocks; normal work keeps20tick starts while repeated overruns force gaps.
  ControlPacer many(20);uint32_t now=0;many.begin(now);
  for(int i=0;i<10000;++i){uint32_t work=i%10==0?75:3;now+=work;w=many.afterWork(now);assert(w.ticks>=1&&w.ticks<=20);now+=w.ticks;}
  puts("PASS: nominalperiod, exact/missed deadlines, repeated overrun mandatoryyield, no catchup, tickwrap, nonzero wait");
}
