// Onboard autonomous prototype. No hardware validation or automatic resume.
// V4.13: ESC output. The 17:15 timing log showed ~20ms per ESP32Servo writeMicroseconds (40ms per
// control tick whenever both outputs changed), starving the sonar/BLE loop in autonomous mode only.
// Default now writes the LEDC duty directly (no wait). Set 1 to go back to ESP32Servo.
#ifndef BOAT_USE_ESP32SERVO
#define BOAT_USE_ESP32SERVO 0
#endif
#if BOAT_USE_ESP32SERVO
#include <ESP32Servo.h>
struct EscOut{Servo s;bool begin(uint8_t pin){s.setPeriodHertz(50);s.attach(pin,1000,2000);s.writeMicroseconds(1500);return s.attached();}
  void write(int us){s.writeMicroseconds(us);}bool ok(){return s.attached();}};
#define ESC_KIND "SERVO"
#else
struct EscOut{uint8_t pin=255;bool on=false;
  bool begin(uint8_t p){pin=p;on=ledcAttach(p,50,16);if(on)write(1500);return on;} // 50Hz, 16-bit: 1us ~ 3.3 counts
  void write(int us){if(!on)return;if(us<1000)us=1000;if(us>2000)us=2000;ledcWrite(pin,uint32_t((uint64_t)us*65536ULL/20000ULL));}
  bool ok(){return on;}};
#define ESC_KIND "LEDC"
#endif
#include "soc/gpio_struct.h"
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <BLE2902.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include "AutoPilot.h"
#include "TelemetryTx.h"
#include "ControlPacer.h"

constexpr uint8_t TRIG[5]={16,17,18,19,21},ECHO[5]={33,32,35,34,22};
constexpr uint32_t SLOT_US=65000,ECHO_TIMEOUT_US=25000;
// V4.10 (user 16:30): fire in 3 groups instead of 5 single slots: front pair (LF+RF, opposite
// walls), rear pair (LR+RR), then the front sensor. Each sensor now updates every ~195ms.
constexpr uint8_t GROUP_COUNT=3,NO_CH=255;
constexpr uint8_t GROUPS[GROUP_COUNT][2]={{0,2},{1,3},{4,NO_CH}};
constexpr uint8_t SINGLE_COUNT=5;constexpr uint8_t SINGLES[SINGLE_COUNT][2]={{0,NO_CH},{1,NO_CH},{2,NO_CH},{3,NO_CH},{4,NO_CH}};
// V4.13: echo edges are time-stamped in GPIO interrupts, so a busy control task or BLE call can no
// longer stretch or hide an echo (the old polling loop could miss the falling edge while preempted).
// Set BOAT_ECHO_ISR 0 to fall back to polling the Echo pins in loop() (no interrupts).
#ifndef BOAT_ECHO_ISR
#define BOAT_ECHO_ISR 1
#endif
volatile uint32_t echoRise[5],echoFall[5];volatile uint8_t echoFlag[5]; // bit0 rose, bit1 fell
// Plain (non-template) ISRs: template ISRs share one .iram1 section and the Xtensa linker fails
// with "dangerous relocation: l32r: literal placed after use" (seen on the first V4.13 build).
static inline __attribute__((always_inline)) void echoEdge(uint8_t i,bool high){
  uint32_t t=micros();
  if(high){if(!(echoFlag[i]&1u)){echoRise[i]=t;echoFlag[i]|=1u;}}
  else if((echoFlag[i]&3u)==1u){echoFall[i]=t;echoFlag[i]|=2u;}
}
void IRAM_ATTR echoIsr0(){echoEdge(0,(GPIO.in1.val>>(33-32))&1u);} // LF echo GPIO33
void IRAM_ATTR echoIsr1(){echoEdge(1,(GPIO.in1.val>>(32-32))&1u);} // LR echo GPIO32
void IRAM_ATTR echoIsr2(){echoEdge(2,(GPIO.in1.val>>(35-32))&1u);} // RF echo GPIO35
void IRAM_ATTR echoIsr3(){echoEdge(3,(GPIO.in1.val>>(34-32))&1u);} // RR echo GPIO34
void IRAM_ATTR echoIsr4(){echoEdge(4,(GPIO.in>>22)&1u);}           // F  echo GPIO22
bool sonarGroupedActive=true;
#if BOAT_ECHO_ISR
#define ECHO_KIND "ISR"
#else
#define ECHO_KIND "POLL"
#endif
constexpr uint32_t ECHO_WINDOW_US=ECHO_TIMEOUT_US+5000; // rise (~0.5ms) + up to 25ms echo
const char* SERVICE_UUID="6e400001-b5a3-f393-e0a9-e50e24dcca9e";
const char* RX_UUID="6e400002-b5a3-f393-e0a9-e50e24dcca9e";
const char* TX_UUID="6e400003-b5a3-f393-e0a9-e50e24dcca9e";
EscOut leftESC,rightESC;
BLECharacteristic* tx;
BLE2902* ccc;
boat_auto::TelemetryScheduler telemetryTx;
uint32_t txObservedEpoch=0,lastTxDiagnostic=0,notifyAccepted=0,notifyErrors=0,lastNotifyError=0;
bool txSubscribed=false,notifyFailed=false;
bool txEdgeSeen=false,reportedLink=false,reportedNotify=false;
uint32_t reportedEpoch=0;
QueueHandle_t commands;
portMUX_TYPE sharedMux=portMUX_INITIALIZER_UNLOCKED;
struct Measurement {int mm;uint32_t sampledAt,counter;bool seen;};
Measurement sensorShared[5]={};
boat_auto::Snapshot statusShared={0,0,0,1500,1500,32767,32767,240,0,0,0,boat_auto::DEFAULT_CANAL_MM,boat_auto::STOP_DEFAULT_MM,100,100,0,0,0,boat_auto::KP_DEFAULT,boat_auto::KI_DEFAULT,boat_auto::KD_DEFAULT,0,boat_auto::SPEED_BASE_DEFAULT,boat_auto::SPEED_MAX_DEFAULT,boat_auto::DEAD_US,0,BOAT_LEFT_TRIM_PCT,BOAT_START_STRAIGHT_MS,1,int(boat_auto::BRAKE_MS_DEFAULT),boat_auto::SINGLE_FALLBACK?1:0,int(boat_auto::MAX_CENTERING_DEG)};
struct ControlStats {uint32_t iterations,lastUs,maxUs,missed,forcedYields;int core;};
// V4.12 timing probe (user 17:06): per-1s maxima, sent to the Mac as XA/XB/XC lines and to USB as "# PERF".
// XA ctlWork ctlGap : control-task work time and gap between control iterations (us)
// XB sonarWork sonarGap : one sonar group measurement time and gap between group starts (us)
// XC teleWork noRise noEcho : BLE send work (us); misses where Echo never rose / rose but no echo returned
struct PerfWindow {uint32_t ctlWork,ctlGap,sonarWork,sonarGap,teleWork,noRise,noEcho;};
PerfWindow perf={};
uint32_t lastCtlStart=0,lastSonarStart=0,lastPerf=0;
ControlStats controlStats={0,0,0,0,0,-1};
uint32_t lastControlDiagnostic=0;
bool bleConnected=false,priorityStop=false;
uint32_t bleEpoch=0,stopEpoch=0;
boat_auto::Reason priorityReason=boat_auto::USER;
struct Command {char line[20];uint32_t receivedAt,connectionEpoch,stopGeneration;bool fromBle;};
uint8_t nextGroup=0;uint16_t sequence=0;
uint32_t lastPid=0,lastGains=0,lastQ=0,lastH=0;
uint32_t lastSample=0,lastU=0,lastM=0,lastN=0,lastK=0,lastF=0,lastG=0,lastB=0,lastV=0;
char usbLine[20];uint8_t usbUsed=0;bool usbOverflow=false;

void requestStop(boat_auto::Reason reason){
  portENTER_CRITICAL(&sharedMux);priorityStop=true;priorityReason=reason;++stopEpoch;portEXIT_CRITICAL(&sharedMux);
}
void enqueue(const char* line,bool fromBle){
  if(!strcmp(line,"AE")||!strcmp(line,"E")){requestStop(boat_auto::USER);return;}
  Command c={};strncpy(c.line,line,sizeof(c.line)-1);c.receivedAt=millis();c.fromBle=fromBle;
  portENTER_CRITICAL(&sharedMux);c.connectionEpoch=bleEpoch;c.stopGeneration=stopEpoch;portEXIT_CRITICAL(&sharedMux);
  if(xQueueSend(commands,&c,0)!=pdTRUE)requestStop(boat_auto::HEARTBEAT);
}
class ServerCallbacks:public BLEServerCallbacks{
  void onConnect(BLEServer*)override{portENTER_CRITICAL(&sharedMux);bleConnected=true;++bleEpoch;portEXIT_CRITICAL(&sharedMux);}
  void onDisconnect(BLEServer*)override{
    portENTER_CRITICAL(&sharedMux);bleConnected=false;++bleEpoch;priorityStop=true;priorityReason=boat_auto::BLELOST;++stopEpoch;portEXIT_CRITICAL(&sharedMux);
    BLEDevice::startAdvertising();
  }
};
class RxCallbacks:public BLECharacteristicCallbacks{
  void onWrite(BLECharacteristic* c)override{
    String value=c->getValue();size_t n=value.length();
    if(n<2||n>20||value[n-1]!='\n')return;--n;if(n&&value[n-1]=='\r')--n;
    char line[20]={};for(size_t i=0;i<n;++i){if(value[i]<32||value[i]>126)return;line[i]=value[i];}
    enqueue(line,true);
  }
};
class TxCallbacks:public BLECharacteristicCallbacks{
  void onStatus(BLECharacteristic*,Status status,uint32_t code)override{
    // In core3.3.12 notify() reports enqueue success/failure synchronously.
    // This is not an acknowledgement that the phone received a notification.
    portENTER_CRITICAL(&sharedMux);
    if(status==SUCCESS_NOTIFY)++notifyAccepted;
    else if(status==ERROR_GATT||status==ERROR_NO_CLIENT||status==ERROR_NOTIFY_DISABLED||status==ERROR_NO_SUBSCRIBER){
      notifyFailed=true;++notifyErrors;lastNotifyError=code;
    }
    portEXIT_CRITICAL(&sharedMux);
  }
};

void controlTask(void*){
  static boat_auto::AutoPilot pilot;pilot.begin(millis()); // static: not on the 8KB task stack (V4.21 fix)
  uint32_t observed[5]={};bool seen[5]={};
  boat_auto::ControlPacer pacer(pdMS_TO_TICKS(20));pacer.begin(xTaskGetTickCount());
  ControlStats stats={0,0,0,0,0,xPortGetCoreID()};
  int appliedLeft=1500,appliedRight=1500,lastState=boat_auto::IDLE;
  auto applyOutputs=[&](int left,int right,bool force){
    if(force||left!=appliedLeft){leftESC.write(left);appliedLeft=left;}
    if(force||right!=appliedRight){rightESC.write(right);appliedRight=right;}
  };
  for(;;){
    uint32_t workStarted=micros();bool neutralForced=false;
    uint32_t ctlGap=lastCtlStart?uint32_t(workStarted-lastCtlStart):0;lastCtlStart=workStarted;
    Measurement measurements[5];bool connected,stop;uint32_t epoch;boat_auto::Reason reason;
    portENTER_CRITICAL(&sharedMux);
    memcpy(measurements,sensorShared,sizeof(measurements));connected=bleConnected;epoch=bleEpoch;
    stop=priorityStop;reason=priorityReason;priorityStop=false;
    portEXIT_CRITICAL(&sharedMux);
    for(uint8_t i=0;i<5;++i)if(measurements[i].seen&&(!seen[i]||observed[i]!=measurements[i].counter)){
      seen[i]=true;observed[i]=measurements[i].counter;pilot.ingest(i,measurements[i].mm,measurements[i].sampledAt);
    }
    if(stop){
      pilot.emergency(reason);applyOutputs(1500,1500,true);neutralForced=true;
      // Keep post-stop-generation commands; their writes may already be acknowledged by BLE.
    }
    Command command;
    for(int n=0;n<8&&xQueueReceive(commands,&command,0)==pdTRUE;++n){
      uint32_t now=millis();
      portENTER_CRITICAL(&sharedMux);
      bool stopping=priorityStop;boat_auto::Reason stopReason=priorityReason;priorityStop=false;
      uint32_t latestGeneration=stopEpoch;connected=bleConnected;epoch=bleEpoch;
      portEXIT_CRITICAL(&sharedMux);
      if(stopping){pilot.emergency(stopReason);applyOutputs(1500,1500,true);neutralForced=true;}
      if(command.stopGeneration!=latestGeneration||uint32_t(now-command.receivedAt)>200)continue;
      if(command.fromBle&&(!connected||command.connectionEpoch!=epoch))continue;
      // Heartbeats retain their reception age; start checks use current time so a
      // sensor sample captured after command reception cannot look like a clock wrap.
      pilot.command(command.line,!strcmp(command.line,"AH")?command.receivedAt:now,connected);
    }
    // Recheck the priority stop after commands; no BLE/Serial/sonar waits run on this task.
    portENTER_CRITICAL(&sharedMux);stop=priorityStop;reason=priorityReason;priorityStop=false;connected=bleConnected;portEXIT_CRITICAL(&sharedMux);
    if(stop){pilot.emergency(reason);applyOutputs(1500,1500,true);neutralForced=true;}
    pilot.tick(millis(),connected);
    boat_auto::Snapshot snapshot=pilot.snapshot();
    bool newlyStopped=snapshot.state!=lastState&&(snapshot.state==boat_auto::RETURN||snapshot.state==boat_auto::BRAKE||snapshot.state==boat_auto::IDLE||snapshot.state==boat_auto::STOP||snapshot.state==boat_auto::FAULT||snapshot.state==boat_auto::DONE||snapshot.state==boat_auto::READY);
    applyOutputs(snapshot.leftUs,snapshot.rightUs,newlyStopped&&!neutralForced);lastState=snapshot.state;
    stats.lastUs=uint32_t(micros()-workStarted);if(stats.lastUs>stats.maxUs)stats.maxUs=stats.lastUs;++stats.iterations;
    boat_auto::ControlWait wait=pacer.afterWork(xTaskGetTickCount());
    if(wait.missed){++stats.missed;++stats.forcedYields;}
    portENTER_CRITICAL(&sharedMux);statusShared=snapshot;controlStats=stats;
    if(stats.lastUs>perf.ctlWork)perf.ctlWork=stats.lastUs;if(ctlGap>perf.ctlGap)perf.ctlGap=ctlGap;portEXIT_CRITICAL(&sharedMux);
    // Always block at least one tick. An overrun must never cause a busy catch-up loop.
    vTaskDelay(TickType_t(wait.ticks));
  }
}
void reportControl(){
  uint32_t now=millis();if(uint32_t(now-lastControlDiagnostic)<1000)return;lastControlDiagnostic=now;
  ControlStats s;portENTER_CRITICAL(&sharedMux);s=controlStats;portEXIT_CRITICAL(&sharedMux);
  char line[128];int n=snprintf(line,sizeof(line),"# CTRL core=%d count=%lu last_us=%lu max_us=%lu missed=%lu forced_yield=%lu\n",s.core,
    (unsigned long)s.iterations,(unsigned long)s.lastUs,(unsigned long)s.maxUs,(unsigned long)s.missed,(unsigned long)s.forcedYields);
  if(n>0&&n<int(sizeof(line))&&Serial.availableForWrite()>=n)Serial.write((const uint8_t*)line,n);
}
// USB-only tuning log; BLE telemetry and app 1.4 protocol are unchanged.
void reportPid(const boat_auto::Snapshot& s,uint32_t now){
  char line[112];int n=0;
  if(s.state==boat_auto::CRUISE&&uint32_t(now-lastPid)>=200){lastPid=now;
    n=snprintf(line,sizeof(line),"# PID t=%lu mode=%d hd10=%d off=%d p=%d i=%d d=%d L=%d R=%d\n",(unsigned long)now,s.ctrlMode,s.heading10,s.centerMm,s.pUs,s.iUs,s.dUs,s.leftUs,s.rightUs);
  }else if(uint32_t(now-lastGains)>=5000){lastGains=now;
    n=snprintf(line,sizeof(line),"# GAINS kp=%d ki=%d kd=%d (P kp ki kd) cal_rotate=%d\n",s.kp,s.ki,s.kd,boat_auto::CAL_ROTATE?1:0);
  }
  if(n>0&&n<int(sizeof(line))&&Serial.availableForWrite()>=n)Serial.write((const uint8_t*)line,n);
}
void sendLine(const char* line){
  size_t length=strlen(line);if(length>20)return;
  if(Serial.availableForWrite()>=int(length))Serial.write((const uint8_t*)line,length);
  telemetryTx.offer(line,millis());
}
void seedTelemetry(uint32_t now){
  boat_auto::Snapshot s;portENTER_CRITICAL(&sharedMux);s=statusShared;portEXIT_CRITICAL(&sharedMux);
  char line[24];telemetryTx.offer("V 4\n",now);
  snprintf(line,sizeof(line),"U %d %d %d\n",s.state,s.reason,s.calibrated);telemetryTx.offer(line,now);
  snprintf(line,sizeof(line),"G %d %d\n",s.canalMm,s.stopMm);telemetryTx.offer(line,now);
  snprintf(line,sizeof(line),"B %d %d\n",s.leftBaseMm,s.rightBaseMm);telemetryTx.offer(line,now);
  snprintf(line,sizeof(line),"K %d %d\n",s.boatSpanMm,s.calProgress);telemetryTx.offer(line,now);
}
void pumpTelemetryInner();
void pumpTelemetry(){
  uint32_t t0=micros();pumpTelemetryInner();uint32_t w=uint32_t(micros()-t0);
  portENTER_CRITICAL(&sharedMux);if(w>perf.teleWork)perf.teleWork=w;portEXIT_CRITICAL(&sharedMux);
}
void pumpTelemetryInner(){
  uint32_t now=millis(),epoch;bool connected;
  portENTER_CRITICAL(&sharedMux);connected=bleConnected;epoch=bleEpoch;portEXIT_CRITICAL(&sharedMux);
  bool subscribed=connected&&tx&&ccc&&ccc->getNotifications();
  if(!txEdgeSeen||connected!=reportedLink||subscribed!=reportedNotify||epoch!=reportedEpoch){
    char line[96];int n=snprintf(line,sizeof(line),"# BLE link=%d notify=%d epoch=%lu heap=%u\n",connected?1:0,subscribed?1:0,(unsigned long)epoch,unsigned(ESP.getFreeHeap()));
    if(n>0&&n<int(sizeof(line))&&Serial.availableForWrite()>=n){
      Serial.write((const uint8_t*)line,n);txEdgeSeen=true;reportedLink=connected;reportedNotify=subscribed;reportedEpoch=epoch;
    }
  }
  if(epoch!=txObservedEpoch||!subscribed){telemetryTx.clear();txSubscribed=false;txObservedEpoch=epoch;}
  if(!subscribed)return;
  if(!txSubscribed){telemetryTx.clear();seedTelemetry(now);txSubscribed=true;}
  boat_auto::TelemetryPacket packet;
  if(telemetryTx.pop(now,packet)){
    portENTER_CRITICAL(&sharedMux);notifyFailed=false;portEXIT_CRITICAL(&sharedMux);
    tx->setValue((const uint8_t*)packet.line,strlen(packet.line));tx->notify();
    telemetryTx.attemptCompleted(millis()); //Do not catch up in a burst if a stack call took time.
    portENTER_CRITICAL(&sharedMux);bool failed=notifyFailed;portEXIT_CRITICAL(&sharedMux);
    if(failed)telemetryTx.retry(packet); //Paced retry; never a blocking resend loop.
  }
  if(uint32_t(now-lastTxDiagnostic)>=1000){
    lastTxDiagnostic=now;uint32_t accepted,errors,error;
    portENTER_CRITICAL(&sharedMux);accepted=notifyAccepted;errors=notifyErrors;error=lastNotifyError;portEXIT_CRITICAL(&sharedMux);
    char line[128];int n=snprintf(line,sizeof(line),"# TX paced1 accepted=%lu errors=%lu code=%lu pending=%d expiredD=%lu\n",
      (unsigned long)accepted,(unsigned long)errors,(unsigned long)error,telemetryTx.pendingCount(),(unsigned long)telemetryTx.expiredDistances());
    if(n>0&&n<int(sizeof(line))&&Serial.availableForWrite()>=n)Serial.write((const uint8_t*)line,n);
  }
}
void publish(uint8_t i,int mm,uint32_t at,uint32_t riseUs){
  portENTER_CRITICAL(&sharedMux);sensorShared[i].mm=mm;sensorShared[i].sampledAt=at;++sensorShared[i].counter;sensorShared[i].seen=true;portEXIT_CRITICAL(&sharedMux);
  char line[24];snprintf(line,sizeof(line),"D %u %d %u %u\n",unsigned(i),mm,unsigned(sequence++),unsigned(riseUs>9999?9999:riseUs));sendLine(line);
}
void sample(){
  uint32_t sonarStart=micros();
  uint32_t sonarGap=lastSonarStart?uint32_t(sonarStart-lastSonarStart):0;lastSonarStart=sonarStart;
  bool grouped;portENTER_CRITICAL(&sharedMux);grouped=statusShared.sonarGrouped!=0;portEXIT_CRITICAL(&sharedMux);
  if(grouped!=sonarGroupedActive){sonarGroupedActive=grouped;nextGroup=0;}
  const uint8_t (*table)[2]=grouped?GROUPS:SINGLES;uint8_t count=grouped?GROUP_COUNT:SINGLE_COUNT;
  const uint8_t* g=table[nextGroup%count];nextGroup=(nextGroup+1)%count;
  uint8_t n=g[1]==NO_CH?1:2;
  for(uint8_t k=0;k<n;++k){digitalWrite(TRIG[g[k]],LOW);echoFlag[g[k]]=0;}
  delayMicroseconds(2);
  for(uint8_t k=0;k<n;++k)digitalWrite(TRIG[g[k]],HIGH);
  delayMicroseconds(10);
  for(uint8_t k=0;k<n;++k)digitalWrite(TRIG[g[k]],LOW);
  uint32_t start=micros();
  // Wait for the falling edges (or the window). Timing comes from the ISR, not from this loop.
  while(uint32_t(micros()-start)<ECHO_WINDOW_US){
    bool all=true;
    for(uint8_t k=0;k<n;++k){
#if !BOAT_ECHO_ISR
      echoEdge(g[k],digitalRead(ECHO[g[k]]));                 // polling fallback
#endif
      if(!(echoFlag[g[k]]&2u))all=false;
    }
    if(all)break;
#if BOAT_ECHO_ISR
    delayMicroseconds(100);
#endif
  }
  uint32_t at=millis();
  for(uint8_t k=0;k<n;++k){
    uint8_t c=g[k],f=echoFlag[c];bool up=f&1u,done=f&2u;
    uint32_t width=done?uint32_t(echoFall[c]-echoRise[c]):0;
    uint32_t pulse=done&&width<=ECHO_TIMEOUT_US?width:0;
    int mm=pulse?int((pulse*343UL+1000UL)/2000UL):-1;if(mm<20||mm>4000)mm=-1;
    if(mm<0){if(!up)++perf.noRise;else ++perf.noEcho;}
    publish(c,mm,at,up?uint32_t(echoRise[c]-start):0);
  }
  uint32_t work=uint32_t(micros()-sonarStart);
  portENTER_CRITICAL(&sharedMux);if(work>perf.sonarWork)perf.sonarWork=work;if(sonarGap>perf.sonarGap)perf.sonarGap=sonarGap;portEXIT_CRITICAL(&sharedMux);
}
void reportPerf(uint32_t now){
  if(uint32_t(now-lastPerf)<1000)return;lastPerf=now;
  PerfWindow w;portENTER_CRITICAL(&sharedMux);w=perf;perf=PerfWindow{};portEXIT_CRITICAL(&sharedMux);
  auto cap=[](uint32_t v){return unsigned(v>99999?99999:v);};
  char line[24];
  snprintf(line,sizeof(line),"XA %u %u\n",cap(w.ctlWork),cap(w.ctlGap));telemetryTx.offer(line,now);
  snprintf(line,sizeof(line),"XB %u %u\n",cap(w.sonarWork),cap(w.sonarGap));telemetryTx.offer(line,now);
  snprintf(line,sizeof(line),"XC %u %u %u\n",cap(w.teleWork),unsigned(w.noRise>99?99:w.noRise),unsigned(w.noEcho>99?99:w.noEcho));telemetryTx.offer(line,now);
  char text[128];int n2=snprintf(text,sizeof(text),"# PERF ctl=%u gap=%u sonar=%u sgap=%u tele=%u norise=%u noecho=%u\n",
    cap(w.ctlWork),cap(w.ctlGap),cap(w.sonarWork),cap(w.sonarGap),cap(w.teleWork),unsigned(w.noRise),unsigned(w.noEcho));
  if(n2>0&&n2<int(sizeof(text))&&Serial.availableForWrite()>=n2)Serial.write((const uint8_t*)text,n2);
}
void bootStage(const char* stage){
  Serial.printf("# BOOT %s heap=%u maxblock=%u\n",stage,unsigned(ESP.getFreeHeap()),unsigned(ESP.getMaxAllocHeap()));
  Serial.flush();
}
void bootFatal(const char* stage){
  if(leftESC.ok())leftESC.write(1500);
  if(rightESC.ok())rightESC.write(1500);
  for(;;){Serial.printf("# FATAL %s; motors neutral; reset after checking boot log\n",stage);Serial.flush();delay(1000);}
}
void setup(){
  // Keep startup failures visible even if PWM or Bluetooth initialization never returns.
  Serial.begin(115200);delay(100);Serial.println("# BOAT_AUTO V4.29 pid3 W2100 L180 GO1s PERF BRK1s FB1 CTR12 RET TURNTEST360 SCAN360 LITE REV% SKIP200 RT2 P15 ARR360 " ESC_KIND " " ECHO_KIND " S1600/1750 LIM1100-1900 DZ60 STOP1000+REV JOY SET SONAR3G GO_ALWAYS NOBLINDSTOP test1 bootdiag3 paced1 APPcore1");bootStage("00 setup entered");
  bootStage("01 attach left GPIO25 " ESC_KIND);leftESC.begin(25);
  bootStage("02 attach right GPIO26 " ESC_KIND);rightESC.begin(26);
  if(!leftESC.ok()||!rightESC.ok())bootFatal("ESC attach failed");
  bootStage("03 ESC neutral; sonar pins");
  for(uint8_t i=0;i<5;++i){pinMode(TRIG[i],OUTPUT);digitalWrite(TRIG[i],LOW);pinMode(ECHO[i],INPUT);}
#if BOAT_ECHO_ISR
  attachInterrupt(digitalPinToInterrupt(33),echoIsr0,CHANGE);attachInterrupt(digitalPinToInterrupt(32),echoIsr1,CHANGE);
  attachInterrupt(digitalPinToInterrupt(35),echoIsr2,CHANGE);attachInterrupt(digitalPinToInterrupt(34),echoIsr3,CHANGE);
  attachInterrupt(digitalPinToInterrupt(22),echoIsr4,CHANGE);
#endif
  commands=xQueueCreate(8,sizeof(Command));if(!commands)bootFatal("command queue allocation failed");
  bootStage("04 BLE init begin");
  // Core3.3.12 returns false on initialization failure. Never proceed into a
  // waiting GATT operation with an uninitialized controller.
  if(!BLEDevice::init("BOAT_AUTO"))bootFatal("BLE init returned false");
  bootStage("05 BLE init done; server begin");
  BLEServer* server=BLEDevice::createServer();if(!server)bootFatal("BLE server allocation failed");
  server->setCallbacks(new ServerCallbacks());bootStage("06 server done; service begin");
  BLEService* service=server->createService(SERVICE_UUID);if(!service)bootFatal("BLE service allocation failed");
  bootStage("07 service done; characteristics begin");
  tx=service->createCharacteristic(TX_UUID,BLECharacteristic::PROPERTY_NOTIFY);if(!tx)bootFatal("BLE TX allocation failed");
  tx->setCallbacks(new TxCallbacks());
  ccc=new BLE2902();tx->addDescriptor(ccc);
  BLECharacteristic* rx=service->createCharacteristic(RX_UUID,BLECharacteristic::PROPERTY_WRITE|BLECharacteristic::PROPERTY_WRITE_NR);
  if(!rx)bootFatal("BLE RX allocation failed");rx->setCallbacks(new RxCallbacks());
  bootStage("08 characteristics done; service start");service->start();
  bootStage("09 service started; control task begin");
  // Initialize the Bluetooth stack before starting concurrent motor updates.
  // No advertisement is sent until the command consumer is ready.
  if(xTaskCreatePinnedToCore(controlTask,"boat_auto_control",8192,nullptr,5,nullptr,1)!=pdPASS)bootFatal("control task allocation failed");
  bootStage("10 control task created; advertise begin");
  BLEAdvertising* advertising=BLEDevice::getAdvertising();if(!advertising)bootFatal("BLE advertising allocation failed");
  advertising->addServiceUUID(SERVICE_UUID);advertising->setScanResponse(true);BLEDevice::startAdvertising();
  bootStage("11 advertising requested");Serial.println("# READY BOAT_AUTO V4.29 pid3 W2100 L180 GO1s PERF BRK1s FB1 CTR12 RET TURNTEST360 SCAN360 LITE REV% SKIP200 RT2 P15 ARR360 " ESC_KIND " " ECHO_KIND " S1600/1750 LIM1100-1900 DZ60 STOP1000+REV JOY SET SONAR3G GO_ALWAYS NOBLINDSTOP test1 bootdiag3 paced1 APPcore1");lastSample=micros();
}
void loop(){
  pumpTelemetry(); //Before pulseIn, so measurement waits cannot starve the TX scheduler.
  for(int n=0;n<32&&Serial.available();++n){char ch=Serial.read();if(ch=='\n'){
      usbLine[usbUsed]='\0';if(!usbOverflow&&usbUsed)enqueue(usbLine,false);usbUsed=0;usbOverflow=false;
    }else if(ch!='\r'){if(ch<32||ch>126)usbOverflow=true;else if(!usbOverflow&&usbUsed<sizeof(usbLine)-1)usbLine[usbUsed++]=ch;else usbOverflow=true;}}
  uint32_t nowUs=micros();if(uint32_t(nowUs-lastSample)>=SLOT_US){lastSample=nowUs;sample();}
  boat_auto::Snapshot s;portENTER_CRITICAL(&sharedMux);s=statusShared;portEXIT_CRITICAL(&sharedMux);
  uint32_t now=millis();char line[24];
  if(uint32_t(now-lastU)>=100){lastU=now;snprintf(line,sizeof(line),"U %d %d %d\n",s.state,s.reason,s.calibrated);sendLine(line);}
  if(uint32_t(now-lastM)>=200){lastM=now;snprintf(line,sizeof(line),"M %d %d\n",s.leftUs,s.rightUs);sendLine(line);}
  if(uint32_t(now-lastN)>=400){lastN=now;snprintf(line,sizeof(line),"N %d %d\n",s.heading10,s.centerMm);sendLine(line);}
  if(uint32_t(now-lastK)>=400){lastK=now;snprintf(line,sizeof(line),"K %d %d\n",s.boatSpanMm,s.calProgress);sendLine(line);}
  if(uint32_t(now-lastF)>=400){lastF=now;snprintf(line,sizeof(line),"F %d %d\n",s.frontChecked,s.frontTracked);sendLine(line);}
  if(uint32_t(now-lastG)>=400){lastG=now;snprintf(line,sizeof(line),"G %d %d\n",s.canalMm,s.stopMm);sendLine(line);}
  if(uint32_t(now-lastB)>=400){lastB=now;snprintf(line,sizeof(line),"B %d %d\n",s.leftBaseMm,s.rightBaseMm);sendLine(line);}
  if(uint32_t(now-lastV)>=1000){lastV=now;sendLine("V 4\n");}
  if(uint32_t(now-lastQ)>=200){lastQ=now;snprintf(line,sizeof(line),"Q %d %d %d\n",s.pUs,s.iUs,s.dUs);telemetryTx.offer(line,now);
    snprintf(line,sizeof(line),"C %d\n",s.ctrlMode);telemetryTx.offer(line,now);}
  if(uint32_t(now-lastH)>=1000){lastH=now;snprintf(line,sizeof(line),"H %d %d %d\n",s.kp,s.ki,s.kd);telemetryTx.offer(line,now);
    snprintf(line,sizeof(line),"S %d %d %d %d\n",s.speedBase,s.speedMax,s.deadUs,s.minFilter);telemetryTx.offer(line,now);
    snprintf(line,sizeof(line),"R %d %ld %d %d\n",s.leftTrimPct,s.startStraightMs,s.sonarGrouped,s.brakeMs);telemetryTx.offer(line,now);
    snprintf(line,sizeof(line),"XF %d %d\n",s.fallback,s.centerDeg);telemetryTx.offer(line,now);
    snprintf(line,sizeof(line),"XU %d %d\n",s.turnUs,s.turnRevPct);telemetryTx.offer(line,now);       // V4.18 turn test values
    for(int k=0;k<boat_auto::TURN_ANGLES_N;++k){snprintf(line,sizeof(line),"XK %d %ld %ld\n",boat_auto::TURN_ANGLE_OF[k],s.turnMs[k],s.kickMs[k]);telemetryTx.offer(line,now);}
    snprintf(line,sizeof(line),"XY %d %d %d %d\n",s.scanStart,s.scanDir,s.scanFarMm,s.scanMinDeg);telemetryTx.offer(line,now); // V4.21 scan
    snprintf(line,sizeof(line),"XZ %d\n",s.scanSkipMs);telemetryTx.offer(line,now); // V4.26 skipped start of the spin
    snprintf(line,sizeof(line),"XT %d %d %d\n",s.scanRt,s.scanConfirm,s.scanStopAngle);telemetryTx.offer(line,now); // V4.27 real-time scan
    snprintf(line,sizeof(line),"XV %d %d %d %d %d\n",s.arriveScan,s.arriveFwdDeg,s.arriveMax,s.arriveCount,s.arriveDecision);telemetryTx.offer(line,now); // V4.29 arrival check
    snprintf(line,sizeof(line),"XS %d %d %d %d\n",s.scanCenter,s.scanWidth,s.scanSamples,s.scanPlan);telemetryTx.offer(line,now);}
  pumpTelemetry(); //At most one more packet only if >=12ms elapsed during measurement.
  reportControl();
  reportPerf(now);
  reportPid(s,now);
  delay(1);
}
