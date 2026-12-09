#pragma once
#include "../AutoPilot.h"
#include <cassert>
#include <cstdint>
namespace scenario {
using namespace boat_auto;
inline void feed(AutoPilot& p,uint32_t t,int lf=470,int lr=470,int rf=470,int rr=470,int front=1500,bool hb=true){
  int mm[]={lf,lr,rf,rr,front};for(int i=0;i<5;++i)p.ingest(i,mm[i],t);
  if(hb)p.command("AH",t,true);p.tick(t,true);
}
inline void neutral(const AutoPilot& p){auto s=p.snapshot();assert(s.leftUs==1500&&s.rightUs==1500);}
inline uint32_t search(AutoPilot& p,uint32_t t=6000,int lf=470,int lr=470,int rf=470,int rr=470,int front=1500){
  p.begin(t-6000);feed(p,t,lf,lr,rf,rr,front);assert(p.command("AC",t,true));
  assert(p.snapshot().state==SEARCH&&!p.snapshot().calibrated);neutral(p);return t;
}
inline uint32_t align(AutoPilot& p,uint32_t t=6000,int lf=470,int lr=470,int rf=470,int rr=470,int front=1500){
  search(p,t,lf,lr,rf,rr,front);feed(p,t+400,lf,lr,rf,rr,front);
  int frames=front<0?5:3;
  for(int j=1;j<=frames;++j)feed(p,t+400+j*325,lf,lr,rf,rr,front);
  assert(p.snapshot().state==ALIGN);neutral(p);return t+400+frames*325;
}
inline uint32_t ready(AutoPilot& p,uint32_t t=6000,int lf=470,int lr=470,int rf=470,int rr=470,int front=1500){
  t=align(p,t,lf,lr,rf,rr,front);
  for(int j=1;j<=3;++j)feed(p,t+j*325,lf,lr,rf,rr,front);
  assert(p.snapshot().state==READY&&p.snapshot().calibrated);neutral(p);return t+975;
}
inline uint32_t cruise(AutoPilot& p,uint32_t t=6000){
  t=ready(p,t);feed(p,t+20);assert(p.command("AS",t+20,true));
  assert(p.snapshot().state==CRUISE&&!p.snapshot().calibrated);feed(p,t+40);return t+40;
}
}
