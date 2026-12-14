// New, read-only: wait until leg joint speeds are calm before arm handoff.
// Subscribes rt/lowstate, sends NO command. Exit 0 = settled, 2 = timeout.
#include <unitree/robot/channel/channel_factory.hpp>
#include <unitree/robot/channel/channel_subscriber.hpp>
#include <unitree/idl/hg/LowState_.hpp>
#include <atomic>
#include <mutex>
#include <chrono>
#include <thread>
#include <cmath>
#include <cstdio>
#include <cstdlib>
using Clock = std::chrono::steady_clock;
struct S { double leg=1e9; int idx=-1; double gyro=0, tilt=0; bool have=false; Clock::time_point t; };
static std::mutex mx; static S snap;
static void low(const void* raw){
  auto& m = *static_cast<const unitree_hg::msg::dds_::LowState_*>(raw);
  S s; double leg=0; int idx=-1;
  for(int i=0;i<12;++i){ double v=std::abs((double)m.motor_state()[i].dq()); if(std::isfinite(v)&&v>leg){leg=v;idx=i;} }
  double g=0; for(auto v:m.imu_state().gyroscope()) g=std::max(g,std::abs((double)v));
  double tilt=std::max(std::abs((double)m.imu_state().rpy()[0]),std::abs((double)m.imu_state().rpy()[1]));
  s.leg=leg; s.idx=idx; s.gyro=g; s.tilt=tilt; s.have=true; s.t=Clock::now();
  std::lock_guard<std::mutex> l(mx); snap=s;
}
int main(int argc, char** argv){
  double timeout = argc>1 ? atof(argv[1]) : 30.0;
  double thresh  = argc>2 ? atof(argv[2]) : 0.15;
  double calm    = argc>3 ? atof(argv[3]) : 0.5;
  unitree::robot::ChannelFactory::Instance()->Init(0,"eth0");
  unitree::robot::ChannelSubscriber<unitree_hg::msg::dds_::LowState_> ls("rt/lowstate"); ls.InitChannel(low,1);
  auto begin=Clock::now(); Clock::time_point calm_since{}; bool have_calm=false; int last_print=-1;
  while(true){
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
    S s; { std::lock_guard<std::mutex> l(mx); s=snap; }
    auto now=Clock::now();
    double el=std::chrono::duration<double>(now-begin).count();
    if(!s.have || now-s.t>std::chrono::milliseconds(200)){
      printf("[LEG] no fresh lowstate elapsed=%.1f\n", el); fflush(stdout); have_calm=false;
    } else {
      bool ok = s.leg<thresh && s.gyro<0.15 && s.tilt<0.20;
      if(ok){ if(!have_calm){calm_since=now;have_calm=true;} } else { have_calm=false; }
      int tick=(int)(el*2);
      if(tick!=last_print){ printf("[LEG] leg=%.3f idx=%d gyro=%.3f tilt=%.3f calm=%s elapsed=%.1f\n", s.leg,s.idx,s.gyro,s.tilt, have_calm?"y":"n", el); fflush(stdout); last_print=tick; }
      if(have_calm && std::chrono::duration<double>(now-calm_since).count()>=calm){
        printf("[LEG_SETTLE] ok leg=%.3f idx=%d\n", s.leg, s.idx); fflush(stdout); std::_Exit(0);
      }
    }
    if(el>=timeout){ printf("[LEG_SETTLE] timeout\n"); fflush(stdout); std::_Exit(2); }
  }
}
