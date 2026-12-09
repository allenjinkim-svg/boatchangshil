#include "../AutoPilot.h"
#include <cassert>
#include <cmath>
#include <cstdio>
#include <algorithm>

// Ideal point-ray/kinematic regression, not a hydrodynamic or HC-SR04 model.
// Rear wall x=0, side walls y=+-590, exit/end wall x=length. The operator must
// provide rotation clearance in reality; these simulations place the center
// 700mm from the rear wall, independently of its initial heading.
using boat_auto::AutoPilot;
static constexpr double PI=3.14159265358979323846;
struct World {
  double x=700,y=0,yaw=0,rate=0,speed=0,length=6500,gain=.004;
  int distance(int i) const {
    double bx=i==4?400:((i==0||i==2)?50:-50);
    double by=i<2?-120:(i<4?120:0);
    double px=x+bx*std::cos(yaw)-by*std::sin(yaw);
    double py=y+bx*std::sin(yaw)+by*std::cos(yaw);
    double a=yaw+(i<2?-PI/2:(i<4?PI/2:0));
    double dx=std::cos(a),dy=std::sin(a),best=1e9;
    if(std::fabs(dx)>1e-6) for(double wall:{0.,length}) {
      double d=(wall-px)/dx,hit=py+d*dy;
      if(d>=0&&std::fabs(hit)<=590) best=std::min(best,d);
    }
    if(std::fabs(dy)>1e-6) for(double wall:{-590.,590.}) {
      double d=(wall-py)/dy,hit=px+d*dx;
      if(d>=0&&hit>=0&&hit<=length) best=std::min(best,d);
    }
    return best>=20&&best<=4000?int(std::lround(best)):-1;
  }
  void step(int left,int right,double dt) {
    // Independent illustrative ESC model: physical dead band is +/-100us.
    auto force=[](double u){return std::copysign(std::max(0.,std::fabs(u)-100.),u);};
    double l=force(left-1500),r=force(right-1500);
    rate+=(gain*(l-r)-rate)*dt/.15;
    speed+=(.9*(l+r)-speed)*dt/.4;
    yaw+=rate*dt;x+=speed*std::cos(yaw)*dt;y+=speed*std::sin(yaw)*dt;
  }
};
int main() {
  int cases=0;
  for(double length:{3000.,6500.}) for(double gain:{.003,.006}) for(double initialY:{-100.,0.,100.}) {
    for(int angle=0;angle<360;angle+=45) {
      AutoPilot p;p.begin(0);World w;w.y=initialY;w.yaw=angle*PI/180.;w.length=length;w.gain=gain;
      for(int i=0;i<5;i++)p.ingest(i,w.distance(i),6000);
      p.command("AH",6000,true);assert(p.command("AC",6000,true));
      uint32_t sample=6000,readyAt=0,cruiseAt=0;bool started=false;unsigned channel=0;bool done=false;
      for(uint32_t t=6000;t<250000;t+=5) {
        if(t>=sample){p.ingest(channel,w.distance(channel),t);channel=(channel+1)%5;sample+=65;}
        if(t%200==0)p.command("AH",t,true);
        if(t%20==0)p.tick(t,true);
        auto s=p.snapshot();
        if(s.state==boat_auto::READY&&!started){
          assert(s.leftUs==1500&&s.rightUs==1500&&s.calibrated);
          if(!readyAt)readyAt=t;
          if(uint32_t(t-readyAt)>=1000){
            if(!p.command("AS",t,true)){std::printf("AS rejected: initial%d reason%d yaw%.1f\n",angle,p.snapshot().reason,w.yaw*180/PI);return 1;}
            started=true;
          }
        }
        if(s.state==boat_auto::CRUISE&&!cruiseAt){
          cruiseAt=t;
          if(std::cos(w.yaw)<.9){std::printf("Wrong exit: initial%d yaw%.2f\n",angle,w.yaw);return 1;}
        }
        if(s.state==boat_auto::FAULT){
          std::printf("FAULT: L%.0f gain%.3f initial%d x%.0f y%.0f yaw%.1f reason%d at%u\n",length,gain,angle,w.x,w.y,w.yaw*180/PI,s.reason,t);return 1;
        }
        if(s.state==boat_auto::DONE){done=true;assert(s.leftUs==1500&&s.rightUs==1500);break;}
        w.step(s.leftUs,s.rightUs,.005);
        if(w.x<420||std::fabs(w.y)>300){std::puts("Illustrative envelope left");return 1;}
      }
      if(!readyAt||!started||!cruiseAt||!done){std::printf("No completion: L%.0f gain%.3f initial%d\n",length,gain,angle);return 1;}
      ++cases;
    }
  }
  std::printf("PASS: %d ACsearch/READYwait/AScruise ideal-U cases, 8 headings, 3 lateral offsets, 2 lengths and 2 yaw gains; not physical validation\n",cases);
}
