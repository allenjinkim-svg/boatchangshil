#include "../TelemetryTx.h"
#include <assert.h>
#include <stdio.h>
#include <limits.h>
using namespace boat_auto;
int main(){
  TelemetryScheduler tx;TelemetryPacket p;
  assert(!tx.offer("D 0 300 1",0));assert(!tx.offer("D 8 300 1\n",0));assert(!tx.offer("U 0\nU 1\n",0));
  assert(!tx.offer("U 123456789012345678901\n",0));assert(!tx.offer("",0));assert(!tx.offer(nullptr,0));
  const char* lines[]={"M 1500 1500\n","N 32767 32767\n","K 240 100\n","F 1 0\n","G 1180 400\n","B 100 100\n","D 0 300 1\n","D 1 300 2\n","D 2 300 3\n","D 3 300 4\n","D 4 300 5\n","U 0 0 0\n","V 4\n"};
  for(const char* line:lines)assert(tx.offer(line,0));assert(tx.pendingCount()==13);
  assert(tx.pop(0,p)&&!strcmp(p.line,"V 4\n"));assert(!tx.pop(11,p));
  assert(tx.pop(12,p)&&p.line[0]=='U');
  bool seen[13]={};seen[0]=seen[1]=true;
  for(uint32_t t=24;t<=144;t+=12){assert(tx.pop(t,p));assert(!seen[p.slot]);seen[p.slot]=true;}
  assert(!tx.pop(195,p));for(bool value:seen)assert(value);
  //Repeated producer updates cannot grow the queue or replay stale values.
  tx.clear();assert(tx.offer("U 0 0 0\n",0));assert(tx.offer("U 3 0 1\n",1));
  assert(tx.pendingCount()==1&&tx.pop(1,p)&&!strcmp(p.line,"U 3 0 1\n"));
  assert(tx.offer("D 0 300 6\n",2));assert(tx.offer("D 0 -1 7\n",3));assert(tx.pendingCount()==1);
  assert(tx.pop(16,p)&&!strcmp(p.line,"D 0 -1 7\n"));
  //Failed sends retry at the normal paced interval and newer samples supersede retries.
  tx.retry(p);assert(!tx.pop(20,p));assert(tx.pop(31,p)&&!strcmp(p.line,"D 0 -1 7\n"));
  TelemetryPacket old=p;assert(tx.offer("D 0 400 8\n",32));tx.retry(old);
  assert(tx.pop(46,p)&&!strcmp(p.line,"D 0 400 8\n"));
  tx.clear();assert(tx.offer("D 0 400 9\n",0));assert(!tx.pop(301,p));assert(tx.expiredDistances()==1);
  //A state/version stream cannot starve G/B/K and all distances at nominal rates.
  tx.clear();bool received[13]={};uint32_t latestSeq=0;
  for(uint32_t t=0;t<2000;++t){
    if(t%100==0)assert(tx.offer("U 0 0 0\n",t));
    if(t%1000==0)assert(tx.offer("V 4\n",t));
    if(t%400==0)for(int i=0;i<6;++i)assert(tx.offer(lines[i],t));
    if(t%65==0){char d[21];snprintf(d,sizeof(d),"D %u 300 %u\n",unsigned(latestSeq%5),unsigned(latestSeq));++latestSeq;assert(tx.offer(d,t));}
    if(tx.pop(t,p))received[p.slot]=true;
    assert(tx.pendingCount()<=13);
  }
  for(bool value:received)assert(value);
  //Unsigned elapsed arithmetic preserves the minimum attempt gap over millis wrap.
  tx.clear();assert(tx.offer("V 4\n",UINT_MAX-5));assert(tx.pop(UINT_MAX-5,p));tx.retry(p);
  assert(!tx.pop(5,p));assert(tx.pop(9,p));
  tx.clear();assert(!tx.pop(10,p));
  assert(tx.offer("V 4\n",10));assert(tx.pop(10,p));tx.retry(p);tx.attemptCompleted(40);
  assert(!tx.pop(51,p));assert(tx.pop(52,p)); //No catch-up burst after a slow stack call.
  //Model the actual core1 loop: a25ms blocking echo read every65ms and
  //simultaneous400ms detail timers. Pre/post measurement pumps keep all types moving.
  tx.clear();unsigned delivered[13]={};uint32_t lastAttempt=0,lastSample=0,lastU=0,lastM=0,lastDetails=0,lastV=0,seq=0;
  bool attempted=false;
  auto pump=[&](uint32_t now){if(tx.pop(now,p)){
    if(attempted)assert(uint32_t(now-lastAttempt)>=TX_GAP_MS);
    attempted=true;lastAttempt=now;++delivered[p.slot];tx.attemptCompleted(now);
  }};
  for(uint32_t now=0;now<10000;){
    pump(now);
    if(uint32_t(now-lastSample)>=65){lastSample=now;now+=25;char d[21];snprintf(d,sizeof(d),"D %u 300 %u\n",unsigned(seq%5),unsigned(seq));++seq;assert(tx.offer(d,now));}
    if(uint32_t(now-lastU)>=100){lastU=now;tx.offer("U 0 0 0\n",now);}
    if(uint32_t(now-lastM)>=200){lastM=now;tx.offer(lines[0],now);}
    if(uint32_t(now-lastDetails)>=400){lastDetails=now;for(int i=1;i<6;++i)tx.offer(lines[i],now);}
    if(uint32_t(now-lastV)>=1000){lastV=now;tx.offer("V 4\n",now);}
    pump(now);++now;
  }
  assert(delivered[0]>=9&&delivered[1]>=85);
  for(int i=2;i<8;++i)assert(delivered[i]>=20);
  for(int i=8;i<13;++i)assert(delivered[i]>=27);
  puts("PASS: <=20B framing, V/U priority, bounded latest coalescing, detail fairness, pacing, retry, distance expiry, reconnect clear, millis wrap");
}
