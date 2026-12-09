#include "../AutoPilot.h"
#include <cassert>
#include <cmath>
#include <cstdio>

// Independent ideal-wall ray model. This checks signs and coordinate projection;
// it does not model HC-SR04's beam/reflections or validate the physical boat.
using boat_auto::AutoPilot;
static constexpr double PI=3.14159265358979323846;
static int distance(int channel,double offsetMm,double yaw) {
  double along=(channel==0||channel==2)?50.:-50.;
  double transverse=offsetMm+along*std::sin(yaw);
  double numerator=channel<2?590.+transverse:590.-transverse;
  return int(std::lround(numerator/std::cos(yaw)-120.));
}
int main() {
  for(int degrees=-40;degrees<=40;degrees+=10) {
    for(int offset=-120;offset<=120;offset+=60) {
      AutoPilot p;p.begin(0);uint32_t t=6000;double yaw=degrees*PI/180.;
      for(int i=0;i<4;i++) p.ingest(i,distance(i,offset,yaw),t);
      p.command("AH",t,true);p.tick(t,true);auto s=p.snapshot();
      assert(s.heading10!=32767);
      assert(std::abs(s.heading10-degrees*10)<=10);
      assert(std::abs(s.centerMm-offset)<=5);
    }
  }
  std::puts("PASS: independent wall-ray geometry, physical lateral projection and coordinate signs");
}
