// V4.17 return run (AR): reverse along the canal with wall PID until the user stops it (no time/trip logic).
#include "../AutoPilot.h"
#include <cassert>
#include <cstdio>
using namespace boat_auto;
static void feed(AutoPilot& p,uint32_t t,int lf,int lr,int rf,int rr,int f){
  int mm[]={lf,lr,rf,rr,f};for(int i=0;i<5;++i)p.ingest(i,mm[i],t);p.command("AH",t,true);p.tick(t,true);
}
static void run(AutoPilot& p,uint32_t& t,uint32_t until,int lf,int lr,int rf,int rr,int f){for(;t<until;t+=65)feed(p,t,lf,lr,rf,rr,f);}
static void show(const char* w,const AutoPilot& p){auto q=p.snapshot();std::printf("%s st%d mode%d L%d R%d P%d I%d D%d\n",w,q.state,q.ctrlMode,q.leftUs,q.rightUs,q.pUs,q.iUs,q.dUs);}
int main(){
  const int s=(DEFAULT_CANAL_MM-240)/2;
  AutoPilot p;p.begin(0);uint32_t t=6000;feed(p,t,s,s,s,s,1500);
  assert(p.command("AR",t,true)&&p.snapshot().state==RETURN);        // no forward trip needed
  const uint32_t r0=t;run(p,t,r0+2500,s,s,s,s,600);
  auto q=p.snapshot();if(!(q.ctrlMode==MODE_STRAIGHT&&q.leftUs<1500&&q.leftUs==q.rightUs)){show("straight",p);return 1;}
  run(p,t,r0+5000,s+200,s+200,s-200,s-200,800);q=p.snapshot();
  if(!(q.state==RETURN&&q.ctrlMode==MODE_BOTH&&q.leftUs<=1500&&q.rightUs<1500&&q.leftUs>q.rightUs&&q.iUs==0)){show("steer",p);return 1;}
  // Front near or far makes no difference: it keeps reversing until AE.
  run(p,t,r0+30000,s,s,s,s,300);assert(p.snapshot().state==RETURN);
  run(p,t,r0+40000,s,s,s,s,-1);assert(p.snapshot().state==RETURN);
  p.command("AE",t,true);assert(p.snapshot().state==STOP&&p.snapshot().leftUs==1500&&p.snapshot().rightUs==1500);
  // Safety still applies: link loss and near side wall stop the return.
  {AutoPilot a;a.begin(0);uint32_t u=6000;feed(a,u,s,s,s,s,-1);a.command("AR",u,true);a.tick(u+20,false);assert(a.snapshot().reason==BLELOST);}
  {AutoPilot b;b.begin(0);uint32_t u=6000;feed(b,u,s,s,s,s,-1);b.command("AR",u,true);feed(b,u+65,90,s,s,s,-1);feed(b,u+130,90,s,s,s,-1);
   assert(b.snapshot().reason==WALLCLOSE&&b.snapshot().leftUs==1500);}
  // Not while driving forward.
  {AutoPilot c;c.begin(0);uint32_t u=6000;feed(c,u,s,s,s,s,-1);c.command("AS",u,true);assert(!c.command("AR",u,true));}
  std::puts("PASS: V4.17 return run AR (reverse wall PID, runs until AE, reverse steering sign, safety stops)");
}
