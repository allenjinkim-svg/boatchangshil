#pragma once
#include <stdint.h>
#include <stddef.h>
#include <string.h>

namespace boat_auto {
constexpr uint32_t TX_GAP_MS=12,DISTANCE_TX_MAX_AGE_MS=300;
constexpr int TELEMETRY_SLOTS=35; //V,U,M,N,K,F,G,B,D0..D4,Q,H,C,S,R,XA,XB,XC(timing probe),XF,XR,XU,XK45/90/180/360 (turn test), XY,XS (360 scan).
constexpr int DISTANCE_SLOT_END=13;
struct TelemetryPacket {char line[21];uint8_t slot;uint32_t version;};

// Main-loop-only bounded coalescer. No mutex, BLE call, allocation or motor work.
// At most one latest unsent packet per status type/distance channel is retained.
class TelemetryScheduler {
 public:
  void clear(){for(int i=0;i<TELEMETRY_SLOTS;++i)slots_[i].pending=false;hasAttempt_=false;cursor_=2;}
  bool offer(const char* line,uint32_t now){
    if(!line)return false;
    size_t length=0;while(length<=20&&line[length])++length;
    if(length<2||length>20||line[length-1]!='\n')return false;
    for(size_t i=0;i<length-1;++i)if(line[i]<32||line[i]>126)return false;
    int id=key(line);if(id<0)return false;
    Slot& slot=slots_[id];memcpy(slot.line,line,length+1);slot.pending=true;slot.at=now;++slot.version;return true;
  }
  bool pop(uint32_t now,TelemetryPacket& packet){
    if(hasAttempt_&&uint32_t(now-lastAttempt_)<TX_GAP_MS)return false;
    // Never make a delayed old distance appear to be a new measurement on the phone.
    for(int i=8;i<DISTANCE_SLOT_END;++i)if(slots_[i].pending&&uint32_t(now-slots_[i].at)>DISTANCE_TX_MAX_AGE_MS){slots_[i].pending=false;++expired_;}
    int selected=-1;
    if(slots_[0].pending)selected=0; //Version must not sit behind a full sensor/status burst.
    else if(slots_[1].pending)selected=1; //State heartbeat takes precedence over display detail.
    else for(int n=0;n<TELEMETRY_SLOTS-2;++n){int i=2+(cursor_-2+n)%(TELEMETRY_SLOTS-2);if(slots_[i].pending){selected=i;cursor_=i+1;if(cursor_>=TELEMETRY_SLOTS)cursor_=2;break;}}
    if(selected<0)return false;
    Slot& slot=slots_[selected];memcpy(packet.line,slot.line,sizeof(packet.line));packet.slot=uint8_t(selected);packet.version=slot.version;
    slot.pending=false;lastAttempt_=now;hasAttempt_=true;return true;
  }
  void retry(const TelemetryPacket& packet){
    // A newer coalesced value always wins over retrying an older failed transmission.
    if(packet.slot<TELEMETRY_SLOTS&&slots_[packet.slot].version==packet.version)slots_[packet.slot].pending=true;
  }
  void attemptCompleted(uint32_t now){lastAttempt_=now;hasAttempt_=true;}
  uint32_t expiredDistances()const{return expired_;}
  int pendingCount()const{int n=0;for(int i=0;i<TELEMETRY_SLOTS;++i)n+=slots_[i].pending?1:0;return n;}
 private:
  struct Slot {char line[21]={};bool pending=false;uint32_t at=0,version=0;};
  Slot slots_[TELEMETRY_SLOTS];uint32_t lastAttempt_=0,expired_=0;bool hasAttempt_=false;int cursor_=2;
  static int key(const char* line){
    if(line[0]=='X'&&line[2]==' ')switch(line[1]){
      case 'A':return 18;case 'B':return 19;case 'C':return 20;case 'F':return 21;case 'R':return 22;case 'U':return 23;
      case 'K':return line[3]=='4'?24:(line[3]=='9'?25:(line[3]=='1'?(line[4]=='5'?32:26):(line[3]=='3'?(line[4]=='0'?33:27):-1))); // XK 45/90/180(15)/360(30)
      case 'Y':return 28;case 'S':return 29;case 'Z':return 30;case 'T':return 31;case 'V':return 34; // V4.21 scan settings / result
      default:return -1;}
    if(line[1]!=' ')return -1;
    switch(line[0]){case 'V':return 0;case 'U':return 1;case 'M':return 2;case 'N':return 3;case 'K':return 4;case 'F':return 5;case 'G':return 6;case 'B':return 7;
      case 'D':return line[2]>='0'&&line[2]<='4'&&line[3]==' '?8+line[2]-'0':-1;case 'Q':return 13;case 'H':return 14;case 'C':return 15;case 'S':return 16;case 'R':return 17;default:return -1;}
  }
};
} //namespace boat_auto
