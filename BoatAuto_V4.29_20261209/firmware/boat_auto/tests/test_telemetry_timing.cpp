#include "../TelemetryTx.h"
#include <cassert>
#include <cstdio>
#include <cstring>
int main(){boat_auto::TelemetryScheduler t;
 assert(t.offer("XA 120 20015\n",0)&&t.offer("XB 25800 65012\n",0)&&t.offer("XC 1500 3 12\n",0)&&t.offer("D 4 4000 65535 9999\n",0));
 assert(!t.offer("XJ 1\n",0)&&t.pendingCount()==4);
 boat_auto::TelemetryPacket p;int n=0;uint32_t now=0;while(t.pop(now,p)){++n;now+=20;}
 assert(n==4);std::puts("PASS: X timing lines and 20-byte D line with rise delay are queued");}
