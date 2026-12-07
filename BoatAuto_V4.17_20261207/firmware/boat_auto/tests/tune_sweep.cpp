// PID gain robustness sweep (tool, not a pass/fail test). Uses the real AutoPilot code.
// Plant is a guess: unknown yaw response, speed, left/right thrust mismatch, sensor noise,
// 5% dropouts, and side sonar blind beyond 18deg incidence. Ranks gains by worst case.
// Build: c++ -std=c++17 -O2 tests/tune_sweep.cpp -o /tmp/sweep && /tmp/sweep   (4m canal default;
//        add -DBOAT_DEFAULT_CANAL_MM=1180 for the 118cm canal)
#include "../AutoPilot.h"
#ifndef HALF_W
#define HALF_W (DEFAULT_CANAL_MM/2.0)   // walls at +-HALF_W mm
#endif
#include <cmath>
#include <cstdio>
#include <vector>
#include <algorithm>
using namespace boat_auto;
static constexpr double PI=3.14159265358979323846;
struct Plant{double yawGain,yawTau,speedGain,leftGain;};
struct World{
  double x=900,y=0,yaw=0,rate=0,speed=0,length=5000;Plant k;unsigned rng=7;
  double rnd(){rng=rng*1103515245u+12345u;return ((rng>>8)&0xffff)/65535.0;}
  int distance(int i){
    double bx=i==4?400:((i==0||i==2)?50:-50),by=i<2?-120:(i<4?120:0);
    double px=x+bx*std::cos(yaw)-by*std::sin(yaw),py=y+bx*std::sin(yaw)+by*std::cos(yaw);
    double a=yaw+(i<2?-PI/2:(i<4?PI/2:0)),dx=std::cos(a),dy=std::sin(a),best=1e9;
    if(i<4&&std::fabs(yaw)>18*PI/180)return -1;           // specular miss on smooth side wall
#ifndef DROP
#define DROP .05
#endif
    if(rnd()<DROP)return -1;                                // random dropout
    if(std::fabs(dx)>1e-6)for(double w:{0.,length}){double d=(w-px)/dx,h=py+d*dy;if(d>=0&&std::fabs(h)<=HALF_W)best=std::min(best,d);}
    if(std::fabs(dy)>1e-6)for(double w:{-double(HALF_W),double(HALF_W)}){double d=(w-py)/dy,h=px+d*dx;if(d>=0&&h>=0&&h<=length)best=std::min(best,d);}
    best+=(rnd()-.5)*10;                                    // +-5mm
#ifndef MULTIPATH
#define MULTIPATH .07
#endif
    if(i<4&&best<1e8&&rnd()<MULTIPATH)best+=300+rnd()*1200;        // long multipath echo (7% in the 12/07 16:20 log)
    return best>=20&&best<=4000?int(std::lround(best)):-1;
  }
  void step(int left,int right,double dt){
    auto f=[](double u){return std::copysign(std::max(0.,std::fabs(u)-double(DEAD_US)),u);}; // ESC deadband = firmware's
    double l=k.leftGain*f(left-1500),r=f(right-1500);
    rate+=(k.yawGain*(l-r)-rate)*dt/k.yawTau;speed+=(k.speedGain*(l+r)-speed)*dt/.5;
    yaw+=rate*dt;x+=speed*std::cos(yaw)*dt;y+=speed*std::sin(yaw)*dt;
  }
};
struct Result{bool ok;int reason;double maxY,maxYaw,lateRms;};
static Result run(int kp,int ki,int kd,Plant k,double y0,double yaw0,unsigned seed){
  AutoPilot p;p.begin(0);World w;w.k=k;w.y=y0;w.yaw=yaw0*PI/180;w.rng=seed;
  char gains[24];std::snprintf(gains,sizeof gains,"P %d %d %d",kp,ki,kd);p.command(gains,0,true);
  uint32_t sample=5000;unsigned ch=0;bool started=false;double maxY=0,maxYaw=0,sq=0;int n=0;
  for(uint32_t t=5000;t<400000;t+=5){ // slow V4.8 speeds need minutes
    if(t>=sample){p.ingest(ch,w.distance(ch),t);ch=(ch+1)%5;sample+=65;}
    if(t%200==0)p.command("AH",t,true);
    if(t%20==0)p.tick(t,true);
    if(!started&&t>=6000){if(!p.command("AS",t,true))continue;started=true;}
    auto s=p.snapshot();
    if(s.state==FAULT||s.state==STOP)return{false,s.reason,maxY,maxYaw,0};
    if(s.state==DONE)return{true,0,maxY,maxYaw,n?std::sqrt(sq/n):0};
    if(started){maxY=std::max(maxY,std::fabs(w.y));maxYaw=std::max(maxYaw,std::fabs(w.yaw)*180/PI);
      if(w.x>3000){sq+=w.y*w.y;++n;}
      if(std::fabs(w.y)>HALF_W-120)return{false,99,maxY,maxYaw,0};} // hull touches wall
    w.step(s.leftUs,s.rightUs,.005);
  }
  return{false,98,maxY,maxYaw,0};
}
int main(){
  std::vector<Plant> plants;
  for(double g:{.002,.004,.008})for(double tau:{.15,.4})for(double sp:{.6,1.4})for(double lg:{.8,1.,1.15})plants.push_back({g,tau,sp,lg});
  struct Row{int kp,ki,kd,fails;double worstY,worstYaw,meanRms;};std::vector<Row> rows;
  for(int kp:{112,168,250})for(int kd:{150,225,300})for(int ki:{0,90}){
    Row r{kp,ki,kd,0,0,0,0};int cases=0;
    for(auto& k:plants)for(double y0:{-HALF_W/4,0.,HALF_W/4})for(double yaw0:{-10.,0.,10.}){
      Result x=run(kp,ki,kd,k,y0,yaw0,1+cases);++cases;
      if(!x.ok)++r.fails;else{r.worstY=std::max(r.worstY,x.maxY);r.worstYaw=std::max(r.worstYaw,x.maxYaw);r.meanRms+=x.lateRms;}
    }
    r.meanRms/=std::max(1,cases-r.fails);rows.push_back(r);
  }
  std::sort(rows.begin(),rows.end(),[](const Row&a,const Row&b){
    if(a.fails!=b.fails)return a.fails<b.fails;return a.worstYaw+a.worstY/20<b.worstYaw+b.worstY/20;});
  std::printf("cases per gain set: %zu (plants x 3 offsets x 3 headings)\n",plants.size()*9);
  std::printf("  kp  ki  kd fails worst|y|mm worst|yaw|deg meanLateRms mm\n");
  for(size_t i=0;i<rows.size();++i){auto& r=rows[i];
    if(i<20||(r.kp==KP_DEFAULT&&r.ki==KI_DEFAULT&&r.kd==KD_DEFAULT))std::printf("%4d %3d %3d %5d %10.0f %13.1f %14.1f%s\n",r.kp,r.ki,r.kd,r.fails,r.worstY,r.worstYaw,r.meanRms,(r.kp==KP_DEFAULT&&r.ki==KI_DEFAULT&&r.kd==KD_DEFAULT)?"  <- default":"");}
}
