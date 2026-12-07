#pragma once
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>

namespace boat_auto {
enum State { IDLE=0, CAL=1, READY=2, ALIGN=3, CRUISE=4, DONE=5, STOP=6, FAULT=7, SEARCH=8, TEST=9, MANUAL=10, BRAKE=11 };
enum Reason { NONE=0, USER=1, BLELOST=2, HEARTBEAT=3, SIDELOST=4, FRONTLOST=5,
              WALLCLOSE=6, TIMEOUT=7, CALBAD=8, NOTREADY=9, END=10, GEOMETRY=11, EXITNOTFOUND=12 };
constexpr float PI_F=3.14159265358979323846f;
#ifndef BOAT_CAL_ROTATE
#define BOAT_CAL_ROTATE 0
#endif
// Direct-start builds tolerate ~2 consecutive sonar misses per channel (325ms cycle).
#ifndef BOAT_SENSOR_FRESH_MS
#define BOAT_SENSOR_FRESH_MS (BOAT_CAL_ROTATE?700:1100)
#endif
constexpr uint32_t SENSOR_FRESH_MS=BOAT_SENSOR_FRESH_MS, HEARTBEAT_MS=700, BOOT_MS=5000;
constexpr uint32_t ALIGN_TIMEOUT_MS=20000, MISSION_TIMEOUT_MS=240000;
constexpr uint32_t SEARCH_TIMEOUT_MS=120000, SEARCH_PULSE_MS=700, SEARCH_SETTLE_MS=350;
constexpr uint32_t SEARCH_PAUSE_MS=1100, SEARCH_HOLD_MS=3000;
constexpr uint32_t SEARCH_MIN_PAUSE_MS=650;
// V4.1: false = calibration only observes the hand-placed hull (no pivot, no reverse);
// true = original V4 rotating exit search and pivot ALIGN.
constexpr bool CAL_ROTATE=BOAT_CAL_ROTATE!=0;
// V4.7 field tune (user 12/07 16:00): ESC deadband +-80us, straight 1650us, every other
// cruise output and PID gain scaled x0.75 from V4.6 (200->150us base). BOAT_LEGACY_TUNE=1
// restores the V4.6 numbers (used only by the older regression tests).
#ifndef BOAT_LEGACY_TUNE
#define BOAT_LEGACY_TUNE 0
#endif
constexpr bool LEGACY_TUNE=BOAT_LEGACY_TUNE!=0;
constexpr float CRUISE_BASE_US=LEGACY_TUNE?200:150, APPROACH_BASE_US=LEGACY_TUNE?130:98;
// V4.8: cruise speed is a runtime setting, "S straight max" in absolute us (user nerfed the top
// to ~1620us). Defaults straight 1610 / max 1620. Approach and blind speeds follow the straight
// speed (x0.65 / x0.75) but never below the cruise floor (deadband+10).
constexpr int SPEED_BASE_DEFAULT=LEGACY_TUNE?1700:1580, SPEED_MAX_DEFAULT=LEGACY_TUNE?1780:1590; // V4.9 slower
// V4.8 arrival (user 12/07 16:11): front <= stop distance (default 500mm) -> 200ms neutral, then
// full reverse (1290us, the motor limit) until 2s after the trigger, then DONE/neutral. AE, link loss and
// 8cm near-wall still stop at once. Rotate (legacy) builds keep the plain neutral arrival.
constexpr bool BRAKE_ON_ARRIVAL=!LEGACY_TUNE;constexpr uint32_t BRAKE_MS=2000;constexpr int BRAKE_US=1290;
constexpr int STOP_DEFAULT_MM=LEGACY_TUNE?400:500;
constexpr uint32_t CAL_HOLD_TIMEOUT_MS=10000;
// Without the rotating search, AS starts directly from any neutral state (no AC needed).
constexpr bool DIRECT_START=!CAL_ROTATE;
constexpr float START_HEADING_DEG=12; // rotate builds only
// Direct-start cruise adapts instead of refusing: both walls -> PID, one wall -> PID from that
// wall plus the configured canal width (no integral), no wall -> slow straight, stop after 3s.
enum CtrlMode { MODE_NONE=0, MODE_BOTH=1, MODE_LEFT=2, MODE_RIGHT=3, MODE_BLIND=4, MODE_STRAIGHT=5 };
// V4.4: near-wall stops need 2 consecutive readings from the same sensor (one spike never stops);
// the start itself never checks distances; the front arrival stop arms after one front reading beyond it.
constexpr uint8_t CLOSE_CONFIRM=DIRECT_START?2:1;
// V4.5: direct builds keep going without side walls (no blind time limit) and after losing the
// front echo; arrival (front <= stop), near-wall, link, AE and the 240s limit still stop.
constexpr bool BLIND_STOP=!DIRECT_START,FRONT_LOST_STOP=!DIRECT_START;
constexpr uint32_t BLIND_LIMIT_MS=3000;constexpr float BLIND_BASE_US=LEGACY_TUNE?150:112,SINGLE_SIDE_MAX_DEG=30;
// Direct-start cruise holds the last motor command through a short geometry glitch.
constexpr uint32_t GEOMETRY_GRACE_MS=CAL_ROTATE?0:700;
// Wall-following PID. Units: kp us per metre of centre offset, ki us per metre-second,
// kd us per radian of measured heading (heading is the lateral-offset rate / speed, so it
// is used as the derivative instead of differencing noisy 325ms sonar samples).
constexpr int KP_DEFAULT=LEGACY_TUNE?150:168,KI_DEFAULT=LEGACY_TUNE?80:90,KD_DEFAULT=150; // V4.8: Kp,Ki x1.5 steering (user 16:12); Kd 150 beat 225 in tune_sweep
constexpr float P_LIMIT_US=LEGACY_TUNE?52:39,I_LIMIT_US=LEGACY_TUNE?40:30,CORRECTION_LIMIT_US=LEGACY_TUNE?80:60;
// V4.6: the centring pull is capped at what Kd balances at 8deg, so a large offset (wide canal)
// never steers the hull past the sonar's narrow reflection angle. Kp=0..kd*8deg stays linear.
constexpr float MAX_CENTERING_DEG=8;
#ifndef BOAT_DEFAULT_CANAL_MM
#define BOAT_DEFAULT_CANAL_MM 2840 // 1.3m clear on each side + 240mm sensor span (user, 12/07 16:02); was 1180
#endif
constexpr int DEFAULT_CANAL_MM=BOAT_DEFAULT_CANAL_MM,MAX_CANAL_MM=6000;
// Boat veers left at equal commands (user, 12/07): direct-start cruise scales the left forward offset by +5%.
#ifndef BOAT_LEFT_TRIM_PCT
#define BOAT_LEFT_TRIM_PCT 0 // V4.11: default 0 (crashed right at +5%, 16:40); runtime via R
#endif
// V4.11 (user 16:40): "R trimPct straightMs" — left trim -20..20% and a start phase of pure straight
// (equal outputs, no steering) for straightMs (0..240000) after AS. Defaults 0% / 3000ms.
#ifndef BOAT_START_STRAIGHT_MS
#define BOAT_START_STRAIGHT_MS (BOAT_LEGACY_TUNE?0:3000)
#endif
// Integrate only near steady state, so start-up transients cannot wind up an overshoot.
constexpr float I_ZONE_MM=LEGACY_TUNE?80:150,I_ZONE_DEG=6; // V4.7: wider zone removes the slight wall-hugging offset
// Bench/propeller test: "T left right" in us, each 1300..1700, for TEST_MS, then IDLE.
constexpr uint32_t TEST_MS=1500;constexpr int TEST_MIN_US=1300,TEST_MAX_US=1700;
constexpr int FRONT_LOCK_MM=2000; //Heuristic: do not health-lock on marginal3–4m oblique side-wall echoes.
constexpr int NEUTRAL_US=1500, DEAD_US=LEGACY_TUNE?100:60, MAX_US=LEGACY_TUNE?1780:1710;
// V4.9: the deadband is also a runtime setting, "Z us" (20..150, neutral only), because 1610us was
// still too fast on the water (user 16:26): the real ESC start point is below the assumed 1580.
constexpr int DEAD_MIN_US=20,DEAD_MAX_US=150;
// Keep useful output above the configured ESC dead band when tuning DEAD_US.
constexpr int SEARCH_OFFSET_US=DEAD_US+60, ALIGN_MIN_OFFSET_US=DEAD_US+40;
constexpr int CRUISE_MIN_OFFSET_US=DEAD_US+10;
static_assert(SEARCH_OFFSET_US<=MAX_US-NEUTRAL_US,"Search output exceeds motor limit");
static_assert(ALIGN_MIN_OFFSET_US+30<=MAX_US-NEUTRAL_US,"Align output exceeds motor limit");
static_assert(CRUISE_MIN_OFFSET_US<APPROACH_BASE_US,"Cruise floor must remain below slow approach base");
// Manual joystick: "J left right", 1250..1750us requested (outputs still clipped to MAX_US),
// held while J keeps arriving; neutral and IDLE 400ms after the last J.
constexpr int MANUAL_MIN_US=1250,MANUAL_MAX_US=1750;constexpr uint32_t MANUAL_TIMEOUT_MS=400;
inline float clampf(float x,float lo,float hi){return x<lo?lo:(x>hi?hi:x);}
inline float rad(float degrees){return degrees*PI_F/180.f;}
struct Sensor { int mm=-1; uint32_t goodAt=0; bool hasGood=false; int rawMm=-1; uint32_t rawAt=0; bool hasRaw=false; uint8_t closeRun=0,nearRun=0;
  int prevMm=-1; uint32_t prevAt=0; bool hasPrev=false; };
// V4.10 (user 16:30) option: side control uses the smaller of the last two valid readings within
// 450ms, against long multipath echoes (724 -> 358 -> 844mm in the 16:20 log). OFF by default:
// in tune_sweep it lost to the raw value (0 -> 8/324 fails with 7% multipath), because the width
// check already rejects long echoes and the min lags the heading. Runtime "Y 1"/"Y 0" for water A/B.
#ifndef BOAT_SIDE_MIN_FILTER
#define BOAT_SIDE_MIN_FILTER 0
#endif
constexpr bool SIDE_MIN_FILTER_DEFAULT=BOAT_SIDE_MIN_FILTER;constexpr uint32_t SIDE_MIN_WINDOW_MS=450;
struct Geometry { float heading=0, offset=0; };
struct Snapshot { int state,reason,calibrated,leftUs,rightUs,heading10,centerMm,boatSpanMm,calProgress,frontChecked,frontTracked,canalMm,stopMm,leftBaseMm,rightBaseMm,pUs,iUs,dUs,kp,ki,kd,ctrlMode,speedBase,speedMax,deadUs,minFilter,leftTrimPct; long startStraightMs; };

// Command smoothing only: the sonar guidance, never an old manual command watchdog, owns targets.
struct Motor {
  float dead=DEAD_US;
  float offset=0;
  int previousSign=0;
  bool holding=false;
  uint32_t neutralSince=0;
  void reset(){offset=0;previousSign=0;holding=false;}
  void update(float target,float dt,uint32_t now){
    if(fabsf(target)<=dead)target=0;
    int targetSign=target>0?1:(target<0?-1:0),sign=offset>.5f?1:(offset<-.5f?-1:0);
    if(sign)previousSign=sign;
    if(holding){if(uint32_t(now-neutralSince)<200)return;holding=false;previousSign=0;}
    float effective=targetSign&&previousSign&&targetSign!=previousSign?0:target;
    if(fabsf(offset)<=.5f&&fabsf(effective)>dead){offset=effective>0?dead:-dead;return;}
    float step=(effective-offset)*(1-expf(-dt/.08f));
    offset+=clampf(step,-700*dt,700*dt);
    offset=clampf(offset,-float(MAX_US-NEUTRAL_US),float(MAX_US-NEUTRAL_US));
    if(fabsf(effective-offset)<.01f)offset=effective;
    if(fabsf(offset)<=dead&&fabsf(effective)<.5f){offset=0;if(previousSign){holding=true;neutralSince=now;}}
  }
};

class AutoPilot {
 public:
  void begin(uint32_t now){*this=AutoPilot();bootAt_=lastTick_=now;stopMotors();}
  bool active()const{return state_==SEARCH||state_==ALIGN||state_==CRUISE;}
  bool neutralState()const{return state_==IDLE||state_==READY||state_==DONE||state_==STOP||state_==FAULT;}
  void emergency(Reason reason=USER){state_=reason==USER?STOP:FAULT;reason_=reason;invalidatePreparation();stopMotors();resetPid();}
  void ingest(uint8_t index,int mm,uint32_t sampledAt){
    if(index>=5)return;
    Sensor& sn=sensors_[index];
    sn.rawMm=mm;sn.rawAt=sampledAt;sn.hasRaw=true;
    bool valid=mm>=20&&mm<=4000;
    sn.closeRun=mm>=0&&mm<80?uint8_t(sn.closeRun<255?sn.closeRun+1:255):0;
    sn.nearRun=valid&&mm<100?uint8_t(sn.nearRun<255?sn.nearRun+1:255):0;
    if(index==4&&state_==CRUISE&&(!valid||mm>stopMm_))frontArmed_=true;
    if(active()&&sn.closeRun>=CLOSE_CONFIRM){emergency(WALLCLOSE);return;}
    if(state_==SEARCH&&searchPhase_==HOLD&&index==4&&after(sampledAt,candidateAt_)){
      if(valid){
        invalidFront_=0;
        if(mm<exitThreshold())candidateRejected_=true;else ++farFront_;
      }else ++invalidFront_;
    }
    if(valid){if(sensors_[index].hasGood){sensors_[index].prevMm=sensors_[index].mm;sensors_[index].prevAt=sensors_[index].goodAt;sensors_[index].hasPrev=true;}
      sensors_[index].mm=mm;sensors_[index].goodAt=sampledAt;sensors_[index].hasGood=true;
      // A fresh valid front hit is never averaged or delayed by a filter.
      if(index==4&&state_==CRUISE){
        if(mm<=FRONT_LOCK_MM)frontTracked_=true;
        if(mm<=stopMm_&&(frontArmed_||!DIRECT_START)){arrive(sampledAt);}
      }
      if(index==4&&state_==ALIGN&&mm<=stopMm_){emergency(WALLCLOSE);return;}
      if(index<4&&state_==SEARCH&&searchPhase_==HOLD&&after(sampledAt,candidateAt_)){
        candidateMask_|=1u<<index;if(candidateMask_==15){++candidateFrames_;candidateMask_=0;}
      }
      if(index<4){sideMask_|=1u<<index;if(sideMask_==15){++sideGeneration_;sideMask_=0;}}
    }
  }
  bool command(const char* line,uint32_t now,bool connected){
    if(!strcmp(line,"AH")){heartbeatAt_=now;heartbeatSeen_=true;return true;}
    if(!strcmp(line,"AE")||!strcmp(line,"E")){emergency();return true;}
    // V4: calibration is active exit-direction search, never distance-offset correction.
    if(!strcmp(line,"AC")){
      if(!neutralState()||uint32_t(now-bootAt_)<BOOT_MS||!linkFresh(now,connected))return reject(NOTREADY);
      if(freshCount(now)<2)return reject(SIDELOST);
      if(rawClose(now))return reject(WALLCLOSE);
      invalidatePreparation();preparing_=true;
      state_=SEARCH;reason_=NONE;missionAt_=searchAt_=now;stable_=0;sideMask_=0;
      beginPause(now);stopMotors();return true;
    }
    if(!strcmp(line,"AS")){
      // V4.1 direct start (default): any neutral state, no calibration step; the hull is
      // placed roughly wall-parallel by hand. CAL_ROTATE builds keep the V4 READY requirement.
      bool startable=DIRECT_START?(neutralState()&&uint32_t(now-bootAt_)>=BOOT_MS):(state_==READY&&calibrated_&&frontChecked_);
      if(!startable||!linkFresh(now,connected))return reject(NOTREADY);
      if(DIRECT_START){ // V4.4: start first, observe while moving; no distance checks at all here.
        frontArmed_=false;calibrated_=false;preparing_=false;frontTracked_=false;blind_=false;mode_=MODE_NONE;
        state_=CRUISE;reason_=NONE;missionAt_=now;stable_=0;sideMask_=0;
        alignmentGeneration_=sideGeneration_;stopMotors();resetPid();badGeometry_=false;return true;
      }
      for(int i=0;i<4;++i)if(!fresh(i,now))return reject(SIDELOST);
      if(rawClose(now)||(fresh(4,now)&&sensors_[4].mm<=stopMm_))return reject(WALLCLOSE);
      // A newly near front wall contradicts the confirmed exit (e.g. manual180deg repositioning).
      if(!DIRECT_START&&fresh(4,now)&&sensors_[4].mm<exitThreshold())return reject(NOTREADY);
      Geometry g;if(!geometry(now,g))return reject(GEOMETRY);
      if(fabsf(g.heading)>rad(START_HEADING_DEG))return reject(NOTREADY);
      // The explicit start consumes readiness; STOP/DONE/FAULT require another AC (rotate builds).
      calibrated_=false;preparing_=false;frontTracked_=false;
      state_=CRUISE;reason_=NONE;missionAt_=now;stable_=0;sideMask_=0;
      alignmentGeneration_=sideGeneration_;stopMotors();resetPid();badGeometry_=false;return true;
    }
    if(line[0]=='T'){
      // Propeller test: needs BLE + heartbeat like every motor output; no sensor requirement.
      if(!neutralState()||uint32_t(now-bootAt_)<BOOT_MS||!linkFresh(now,connected))return reject(NOTREADY);
      long l,r;if(!parse(line,l,r)||l<TEST_MIN_US||l>TEST_MAX_US||r<TEST_MIN_US||r>TEST_MAX_US)return reject(NOTREADY);
      invalidatePreparation();stopMotors();resetPid();testLeft_=int(l)-NEUTRAL_US;testRight_=int(r)-NEUTRAL_US;
      state_=TEST;reason_=NONE;testAt_=now;return true;
    }
    if(line[0]=='J'){
      if(!(neutralState()||state_==MANUAL)||uint32_t(now-bootAt_)<BOOT_MS||!linkFresh(now,connected))return reject(NOTREADY);
      long l,r;if(!parse(line,l,r)||l<MANUAL_MIN_US||l>MANUAL_MAX_US||r<MANUAL_MIN_US||r>MANUAL_MAX_US)return reject(NOTREADY);
      if(state_!=MANUAL){invalidatePreparation();stopMotors();resetPid();}
      manualLeft_=int(l)-NEUTRAL_US;manualRight_=int(r)-NEUTRAL_US;manualAt_=now;state_=MANUAL;reason_=NONE;return true;
    }
    if(line[0]=='R'){
      if(!neutralState())return reject(NOTREADY);
      long trim,ms;if(!parse(line,trim,ms)||trim<-20||trim>20||ms<0||ms>240000)return reject(NOTREADY);
      leftTrimPct_=int(trim);startStraightMs_=ms;return true;
    }
    if(line[0]=='Y'){
      if(!neutralState())return reject(NOTREADY);
      long v,unused;if(!parse(line,v,unused)||(v!=0&&v!=1))return reject(NOTREADY);
      minFilter_=v==1;return true;
    }
    if(line[0]=='Z'){
      if(!neutralState())return reject(NOTREADY);
      long d,unused;if(!parse(line,d,unused)||d<DEAD_MIN_US||d>DEAD_MAX_US)return reject(NOTREADY);
      deadUs_=int(d);left_.dead=right_.dead=float(d);
      if(speedBase_<=deadUs_+10)speedBase_=deadUs_+11;   // keep straight above the new floor
      if(speedMax_<speedBase_)speedMax_=speedBase_;
      return true;
    }
    if(line[0]=='S'){
      if(!neutralState())return reject(NOTREADY);
      long b,m;if(!parse(line,b,m)||b<NEUTRAL_US+int(floorUs())+1||b>m||m>MAX_US)return reject(NOTREADY);
      speedBase_=int(b)-NEUTRAL_US;speedMax_=int(m)-NEUTRAL_US;return true;
    }
    if(line[0]=='P'){
      // "P kp ki kd" tuning, only while motors are neutral; keeps readiness.
      if(!neutralState())return reject(NOTREADY);
      long kp,ki,kd;if(!parse3(line,kp,ki,kd)||kp<0||kp>3000||ki<0||ki>2000||kd<0||kd>2000)return reject(NOTREADY);
      kp_=int(kp);ki_=int(ki);kd_=int(kd);return true;
    }
    if(line[0]=='G'||line[0]=='B'||line[0]=='W'){
      if(!neutralState())return reject(NOTREADY);
      long a=0,b=0;if(!parse(line,a,b))return reject(NOTREADY);
      bool changed=false;
      if(line[0]=='G'){
        if(a<800||a>MAX_CANAL_MM||b<200||b>1000||boatSpanMm_>=a-200)return reject(NOTREADY);
        changed=a!=canalMm_||b!=stopMm_;canalMm_=int(a);stopMm_=int(b);
      }else if(line[0]=='B'){
        if(a<50||a>1000||b<50||b>1000)return reject(NOTREADY);
        changed=a!=leftBaseMm_||b!=rightBaseMm_;leftBaseMm_=int(a);rightBaseMm_=int(b);
      }else{
        if(a<100||a>1000||a>=canalMm_-200)return reject(NOTREADY);
        changed=a!=boatSpanMm_;boatSpanMm_=int(a);
      }
      if(changed){invalidatePreparation();state_=IDLE;reason_=NONE;stopMotors();}
      return true;
    }
    return false;
  }
  void tick(uint32_t now,bool connected){
    float dt=clampf(uint32_t(now-lastTick_)/1000.f,0,.04f);lastTick_=now;
    Geometry g;bool validGeometry=geometry(now,g);
    heading10_=validGeometry?int(lroundf(g.heading*1800/PI_F)):32767;
    centerMm_=validGeometry?int(lroundf(g.offset)):32767;
    if(state_==READY||state_==TEST||state_==MANUAL||state_==BRAKE||active()){
      if(!connected){emergency(BLELOST);return;}
      if(!linkFresh(now,true)){emergency(HEARTBEAT);return;}
    }
    if(state_==BRAKE){
      if(uint32_t(now-brakeAt_)>=BRAKE_MS){state_=DONE;reason_=END;stopMotors();return;}
      left_.update(BRAKE_US-NEUTRAL_US,dt,now);right_.update(BRAKE_US-NEUTRAL_US,dt,now);return;
    }
    if(state_==MANUAL){
      if(uint32_t(now-manualAt_)>MANUAL_TIMEOUT_MS){state_=IDLE;reason_=NONE;stopMotors();return;}
      left_.update(manualLeft_,dt,now);right_.update(manualRight_,dt,now);return;
    }
    if(state_==TEST){
      if(uint32_t(now-testAt_)>=TEST_MS){state_=IDLE;reason_=NONE;stopMotors();return;}
      left_.update(testLeft_,dt,now);right_.update(testRight_,dt,now);return;
    }
    if(!active())return;
    if(uint32_t(now-missionAt_)>=MISSION_TIMEOUT_MS||(state_==ALIGN&&uint32_t(now-alignAt_)>=ALIGN_TIMEOUT_MS)){emergency(TIMEOUT);return;}
    if(rawClose(now)){emergency(WALLCLOSE);return;}
    if(state_==SEARCH){search(now,dt,validGeometry,g);return;}
    if(FRONT_LOST_STOP&&frontTracked_&&!fresh(4,now)){emergency(FRONTLOST);return;}
    if(state_==CRUISE&&frontTracked_&&(frontArmed_||!DIRECT_START)&&sensors_[4].mm<=stopMm_){arrive(now);return;}
    if(DIRECT_START&&state_==CRUISE){cruiseDirect(now,dt);return;}
    for(int i=0;i<4;++i){if(!fresh(i,now)){emergency(SIDELOST);return;}if(corrected(i)<100){emergency(WALLCLOSE);return;}}
    if(!validGeometry){
      if(!badGeometry_){badGeometry_=true;badGeometryAt_=now;}
      if(uint32_t(now-badGeometryAt_)>=GEOMETRY_GRACE_MS){emergency(GEOMETRY);return;}
      return; // hold last command
    }
    badGeometry_=false;
    float desired=preparing_?0:clampf(-atanf(g.offset/700.f),-rad(10),rad(10));
    float error=desired-g.heading;
    bool frame=alignmentGeneration_!=sideGeneration_;
    if(frame)alignmentGeneration_=sideGeneration_;
    if(CAL_ROTATE&&state_==CRUISE&&fabsf(error)>rad(20)){state_=ALIGN;alignAt_=now;stable_=0;}
    if(state_==ALIGN){
      if(frame)stable_=fabsf(error)<=rad(4)?stable_+1:0;
      if(stable_>=3){
        if(preparing_){
          preparing_=false;calibrated_=true;state_=READY;reason_=NONE;stopMotors();return;
        }
        state_=CRUISE;reason_=NONE;
      }
      else{
        float pivot=ALIGN_MIN_OFFSET_US+30*clampf((fabsf(error)-rad(4))/rad(16),0,1);
        float target=fabsf(error)<=rad(4)?0:(error>0?pivot:-pivot);
        left_.update(target,dt,now);right_.update(-target,dt,now);return;
      }
    }
    // Forward-only cruise. PWM is a command, not a measured speed/thrust.
    float base=cruiseBase();
    float correction=pid(g,dt,base);
    left_.update(clampf(base+correction,CRUISE_MIN_OFFSET_US,MAX_US-NEUTRAL_US),dt,now);
    right_.update(clampf(base-correction,CRUISE_MIN_OFFSET_US,MAX_US-NEUTRAL_US),dt,now);
  }
  Snapshot snapshot()const{
    // K reports readiness only; there is no fictitious percentage for an unknown rotation angle.
    return {int(state_),int(reason_),calibrated_?1:0,NEUTRAL_US+int(lroundf(left_.offset)),NEUTRAL_US+int(lroundf(right_.offset)),heading10_,centerMm_,boatSpanMm_,calibrated_?100:0,frontChecked_?1:0,frontTracked_?1:0,canalMm_,stopMm_,leftBaseMm_,rightBaseMm_,int(lroundf(pUs_)),int(lroundf(integral_)),int(lroundf(dUs_)),kp_,ki_,kd_,state_==CRUISE?mode_:int(MODE_NONE),NEUTRAL_US+speedBase_,NEUTRAL_US+speedMax_,deadUs_,minFilter_?1:0,leftTrimPct_,startStraightMs_};
  }
  int canalMm()const{return canalMm_;}int stopMm()const{return stopMm_;}
  int leftBaseMm()const{return leftBaseMm_;}int rightBaseMm()const{return rightBaseMm_;}
 private:
  State state_=IDLE;Reason reason_=NONE;bool calibrated_=false,preparing_=false,heartbeatSeen_=false,frontChecked_=false,frontTracked_=false;
  int canalMm_=DEFAULT_CANAL_MM,boatSpanMm_=240,stopMm_=STOP_DEFAULT_MM,leftBaseMm_=100,rightBaseMm_=100;
  Sensor sensors_[5];
  uint32_t bootAt_=0,lastTick_=0,heartbeatAt_=0,missionAt_=0,alignAt_=0;
  uint32_t sideGeneration_=0,alignmentGeneration_=0;unsigned sideMask_=0;int stable_=0;
  enum SearchPhase { PAUSE, PULSE, HOLD };
  SearchPhase searchPhase_=PAUSE;
  uint32_t searchAt_=0,searchPhaseAt_=0,candidateAt_=0;
  unsigned candidateMask_=0;int candidateFrames_=0,farFront_=0,invalidFront_=0;bool candidateRejected_=false;
  int heading10_=32767,centerMm_=32767;Motor left_,right_;
  int testLeft_=0,testRight_=0;uint32_t testAt_=0;
  int manualLeft_=0,manualRight_=0;uint32_t manualAt_=0;uint32_t brakeAt_=0;
  void arrive(uint32_t now){
    reason_=END;
    if(!BRAKE_ON_ARRIVAL){state_=DONE;stopMotors();return;}
    state_=BRAKE;brakeAt_=now;stopMotors();
    left_.holding=right_.holding=true;left_.neutralSince=right_.neutralSince=now; // 200ms neutral before reverse
  }
  bool badGeometry_=false;uint32_t badGeometryAt_=0;
  bool frontArmed_=false;
  int mode_=MODE_NONE;bool blind_=false;uint32_t blindAt_=0;
  int speedBase_=SPEED_BASE_DEFAULT-NEUTRAL_US,speedMax_=SPEED_MAX_DEFAULT-NEUTRAL_US;
  int deadUs_=DEAD_US;bool minFilter_=SIDE_MIN_FILTER_DEFAULT;
  int leftTrimPct_=BOAT_LEFT_TRIM_PCT;long startStraightMs_=BOAT_START_STRAIGHT_MS;
  float leftTrim()const{return 1.f+leftTrimPct_/100.f;}
  float floorUs()const{return LEGACY_TUNE?float(CRUISE_MIN_OFFSET_US):float(deadUs_+10);}
  // V4.8: when steering, the slower side may go down to the deadband (no thrust) for more turning authority.
  float steerFloorUs()const{return LEGACY_TUNE?float(CRUISE_MIN_OFFSET_US):float(deadUs_);}
  float approachUs()const{return LEGACY_TUNE?APPROACH_BASE_US:fmaxf(floorUs(),.65f*speedBase_);}
  float blindUs()const{return LEGACY_TUNE?BLIND_BASE_US:fmaxf(floorUs(),.75f*speedBase_);}
  float cruiseBase()const{float b=float(speedBase_),a=approachUs();return frontTracked_?a+(b-a)*clampf((sensors_[4].mm-stopMm_)/600.f,0,1):b;}
  // One wall only: heading from that pair, lateral offset from the known canal width.
  bool sideGeometry(uint32_t now,bool left,Geometry& g,float& wallMm)const{
    int f=left?0:2,r=left?1:3;if(!fresh(f,now)||!fresh(r,now))return false;
    float a=corrected(f),b=corrected(r);
    float h=left?atan2f(a-b,float(leftBaseMm_)):atan2f(b-a,float(rightBaseMm_));
    if(fabsf(h)>rad(SINGLE_SIDE_MAX_DEG))return false;
    wallMm=.5f*(a+b)*cosf(h);float toCenter=wallMm+.5f*boatSpanMm_-.5f*canalMm_;
    g.heading=h;g.offset=left?toCenter:-toCenter;
    return fabsf(g.offset)<=.5f*(canalMm_-boatSpanMm_);
  }
  void cruiseDirect(uint32_t now,float dt){
    if(uint32_t(now-missionAt_)<uint32_t(startStraightMs_)){ // start: straight ahead, no steering
      for(int i=0;i<4;++i)if(fresh(i,now)&&sensors_[i].nearRun>=CLOSE_CONFIRM){emergency(WALLCLOSE);return;}
      mode_=MODE_STRAIGHT;pUs_=dUs_=0;float base=cruiseBase();
      left_.update(clampf(base,steerFloorUs(),float(speedMax_))*leftTrim(),dt,now);
      right_.update(clampf(base,steerFloorUs(),float(speedMax_)),dt,now);return;
    }
    for(int i=0;i<4;++i)if(fresh(i,now)&&sensors_[i].nearRun>=CLOSE_CONFIRM){emergency(WALLCLOSE);return;}
    Geometry g,gl,gr;float wl=0,wr=0;
    bool both=geometry(now,g),left=!both&&sideGeometry(now,true,gl,wl),right=!both&&sideGeometry(now,false,gr,wr);
    if(left&&right){if(wl<=wr)right=false;else left=false;} // disagreeing sides: trust the nearer wall
    mode_=both?MODE_BOTH:(left?MODE_LEFT:(right?MODE_RIGHT:MODE_BLIND));
    if(left)g=gl;else if(right)g=gr;
    float base=cruiseBase(),correction=0;
    if(mode_==MODE_BLIND){
      if(!blind_){blind_=true;blindAt_=now;}
      if(BLIND_STOP&&uint32_t(now-blindAt_)>=BLIND_LIMIT_MS){emergency(SIDELOST);return;}
      base=fminf(base,blindUs());pUs_=dUs_=0; // straight
      correction=0; // learned trims (integral, 2s average) spun the hull in the sweep; LEFT_TRIM_PCT covers the known bias
    }else{
      blind_=false;heading10_=int(lroundf(g.heading*1800/PI_F));centerMm_=int(lroundf(g.offset));
      correction=pid(g,dt,base,mode_==MODE_BOTH);
    }
    // Left trim after the speed cap: the weaker left motor stays 5% above the right even at the cap (max 1626).
    left_.update(clampf(base+correction,steerFloorUs(),float(speedMax_))*leftTrim(),dt,now);
    right_.update(clampf(base-correction,steerFloorUs(),float(speedMax_)),dt,now);
  }
  int kp_=KP_DEFAULT,ki_=KI_DEFAULT,kd_=KD_DEFAULT;float integral_=0,pUs_=0,dUs_=0;
  void resetPid(){integral_=pUs_=dUs_=0;}
  // Returns the differential correction in us; positive turns clockwise (left motor faster).
  float pid(const Geometry& g,float dt,float base,bool integrate=true){
    float pLimit=kd_>0?fminf(P_LIMIT_US,kd_*rad(MAX_CENTERING_DEG)):P_LIMIT_US;
    pUs_=clampf(-kp_*g.offset/1000.f,-pLimit,pLimit);
    dUs_=-kd_*g.heading;
    float raw=pUs_+integral_+dUs_;
    float increment=-ki_*(g.offset/1000.f)*dt;
    // Conditional integration: only near the wall-parallel line, and never deeper into saturation.
    bool saturated=fabsf(raw)>=CORRECTION_LIMIT_US||base+raw<=steerFloorUs()||base-raw<=steerFloorUs()
      ||base+raw>=speedMax_||base-raw>=speedMax_;
    bool deeper=(raw>0&&increment>0)||(raw<0&&increment<0);
    if(integrate&&fabsf(g.heading)<rad(I_ZONE_DEG)&&fabsf(g.offset)<I_ZONE_MM&&!(saturated&&deeper))integral_=clampf(integral_+increment,-I_LIMIT_US,I_LIMIT_US);
    return clampf(pUs_+integral_+dUs_,-CORRECTION_LIMIT_US,CORRECTION_LIMIT_US);
  }
  void stopMotors(){left_.reset();right_.reset();}
  void invalidatePreparation(){calibrated_=preparing_=frontChecked_=frontTracked_=false;}
  bool reject(Reason r){reason_=r;return false;}
  bool linkFresh(uint32_t now,bool connected)const{return connected&&heartbeatSeen_&&uint32_t(now-heartbeatAt_)<=HEARTBEAT_MS;}
  bool fresh(int i,uint32_t now)const{return sensors_[i].hasGood&&uint32_t(now-sensors_[i].goodAt)<=SENSOR_FRESH_MS;}
  static bool after(uint32_t t,uint32_t reference){return int32_t(t-reference)>0;}
  int freshCount(uint32_t now)const{int count=0;for(int i=0;i<5;++i)if(fresh(i,now))++count;return count;}
  bool rawClose(uint32_t now)const{for(int i=0;i<5;++i)if(sensors_[i].hasRaw&&uint32_t(now-sensors_[i].rawAt)<=SENSOR_FRESH_MS&&sensors_[i].closeRun>=CLOSE_CONFIRM)return true;return false;}
  int exitThreshold()const{return canalMm_>1100?canalMm_:1100;}
  void beginPause(uint32_t now){searchPhase_=PAUSE;searchPhaseAt_=now;stopMotors();}
  void beginPulse(uint32_t now){if(uint32_t(now-searchPhaseAt_)<SEARCH_MIN_PAUSE_MS)return;searchPhase_=PULSE;searchPhaseAt_=now;candidateRejected_=false;stopMotors();}
  void search(uint32_t now,float dt,bool validGeometry,const Geometry& g){
    if(uint32_t(now-searchAt_)>=(CAL_ROTATE?SEARCH_TIMEOUT_MS:CAL_HOLD_TIMEOUT_MS)){emergency(EXITNOTFOUND);return;}
    if(freshCount(now)<2){emergency(SIDELOST);return;}
    if(searchPhase_==PULSE){
      if(uint32_t(now-searchPhaseAt_)>=SEARCH_PULSE_MS){beginPause(now);return;}
      left_.update(SEARCH_OFFSET_US,dt,now);right_.update(-SEARCH_OFFSET_US,dt,now);return;
    }
    stopMotors();
    if(searchPhase_==PAUSE){
      bool newSides=uint32_t(now-searchPhaseAt_)>=SEARCH_SETTLE_MS;
      for(int i=0;i<4;++i)newSides&=fresh(i,now)&&after(sensors_[i].goodAt,searchPhaseAt_+SEARCH_SETTLE_MS);
      if(newSides&&validGeometry&&fabsf(g.heading)<=rad(8)){
        searchPhase_=HOLD;candidateAt_=now;candidateMask_=0;candidateFrames_=farFront_=invalidFront_=0;candidateRejected_=false;return;
      }
      if(CAL_ROTATE&&uint32_t(now-searchPhaseAt_)>=SEARCH_PAUSE_MS)beginPulse(now);
      return;
    }
    if(candidateRejected_||!validGeometry||fabsf(g.heading)>rad(8)||uint32_t(now-candidateAt_)>=SEARCH_HOLD_MS){if(CAL_ROTATE)beginPulse(now);else beginPause(now);return;}
    if(candidateFrames_>=3&&(farFront_>=2||invalidFront_>=5)){
      if(!CAL_ROTATE){ // Hand-placed hull already within +-8deg: neutral READY, no pivot.
        preparing_=false;calibrated_=true;frontChecked_=true;frontTracked_=false;state_=READY;reason_=NONE;stopMotors();return;
      }
      state_=ALIGN;reason_=NONE;alignAt_=now;frontChecked_=true;frontTracked_=false;stable_=0;sideMask_=0;alignmentGeneration_=sideGeneration_;stopMotors();
    }
  }
  float corrected(int i)const{ //Raw distances: no invented stationary sensor offsets.
    const Sensor& s=sensors_[i];
    if(minFilter_&&i<4&&s.hasPrev&&uint32_t(s.goodAt-s.prevAt)<=SIDE_MIN_WINDOW_MS&&s.prevMm<s.mm)return float(s.prevMm);
    return float(s.mm);
  }
  bool geometry(uint32_t now,Geometry& g)const{
    for(int i=0;i<4;++i)if(!fresh(i,now))return false;
    float lf=corrected(0),lr=corrected(1),rf=corrected(2),rr=corrected(3);
    float hl=atan2f(lf-lr,float(leftBaseMm_)),hr=atan2f(rr-rf,float(rightBaseMm_));
    g.heading=.5f*(hl+hr);float lm=.5f*(lf+lr),rm=.5f*(rf+rr);g.offset=.5f*(lm-rm)*cosf(g.heading);
    float projected=(lm+rm+boatSpanMm_)*cosf(g.heading);
    return fabsf(hl-hr)<=rad(20)&&fabsf(g.heading)<=rad(55)&&fabsf(projected-canalMm_)<=.18f*canalMm_;
  }
  static bool parse3(const char* line,long& a,long& b,long& c){
    if(line[1]!=' ')return false;char* end;const char* p=line+2;long* out[3]={&a,&b,&c};
    for(int i=0;i<3;++i){*out[i]=strtol(p,&end,10);if(end==p)return false;if(i<2){if(*end!=' ')return false;p=end+1;}}
    return *end=='\0';
  }
  static bool parse(const char* line,long& a,long& b){
    if(line[1]!=' ')return false;char* end;const char* p=line+2;a=strtol(p,&end,10);if(end==p)return false;
    if(line[0]!='W'&&line[0]!='Z'&&line[0]!='Y'){if(*end!=' ')return false;p=end+1;b=strtol(p,&end,10);if(end==p)return false;}
    return *end=='\0';
  }

};
} //namespace boat_auto
