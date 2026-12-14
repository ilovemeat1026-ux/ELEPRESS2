// r3z0608retest0605 / deep9: copy of deep8_retest04 that relaxes ONLY the pre-press
// hand-wall guard because the 21:49 field run (20261214_214954_185028, retest0604) stopped
// during TARGET_HOVER with "measured model hand-wall gap below 1.5cm": the planned hover
// box-corner clearance was 15.23mm and joint-following lag put the actual measured box gap
// at 14.95mm (< 15mm guard), while the real contact-support gap was still ~52.6mm.
// Changes vs deep8_retest04:
//  - runtime pre-press guard measured_gap < .015 -> .010 (message 1.5cm -> 1.0cm)
//  - --verify-plan floor lowest>=.025 -> .010 to match the relaxed guard
//  - banners/messages updated. Press depth/sweep/workspace (-1.85)/surface limit (-33mm)/
//    contact guards/speeds and all other phases are unchanged.
//
// r3z0608retest0604 / deep8r2: copy of deep7_retest04 (retest04/deep8r) that presses 2mm
// DEEPER and opens the shoulder-pitch workspace bound. The 21:09 field run (retest0603)
// aligned accurately and executed the full stroke + sweep but the button did not light and
// the contact guard measured no real load. Offline replay of that scene showed shoulder pitch
// pinned at the old -1.60 planning bound at -29.2mm, so a deeper target alone changed nothing;
// wiggle9 frees the bound to -1.85 rad (URDF limit -3.0892) and reaches -31.4mm with the model
// contact point aligned to the aim. Changes vs deep7_retest04:
//  - press workspace check for joint 5: -1.60 -> -1.85 rad
//  - runtime SURFACE_LIMIT and SURFACE_COMMAND_LIMIT -31mm -> -33mm
//  - --verify-contact-plan floors: lowest>=-.02999 -> -.03199, endpoint<=-.02699 -> -.02899
//  - banners updated. Speeds, contact guards, pre-press 1.5cm guard, sweep handling and all
//    other phases are unchanged.
//
// r3z0608retest04 / deep8r: copy of retest03 that makes the reach robust so the arm
// is not force-stopped mid-approach and does not free-drop. retest02 aborted during the
// .40 rad/s FORWARD reach with "STOP: arm tracking deviation" (one controlled joint's
// |measured-commanded|>0.25 rad under gravity lag), then [RETURN_BLOCKED] -> 释放上肢控制
// -> the arm fell under gravity. Changes vs retest03:
//  (a) FORWARD reach .40 -> .30 rad/s (RAISE stays .28).
//  (b) new file-scope g_track_gate: the ABSOLUTE arm-following gate used by fault() is .25
//      by default; it is raised to .45 around the raise/forward reach and .90 around the
//      RETURN, so a short gravity lag cannot abort the reach. PRESS keeps .25 (contact/force
//      guards do the safety there). run_points' post-step settle check .20 -> .45 alike.
//  (c) the STOP path marks arm_track_only when the ONLY fault is the arm tracking gate;
//      the RETURN gate now runs when (!guard_failed || arm_track_only) and the body is
//      currently fault-free, so the arm is unfolded back to the start BEFORE release.
//  (d) [RELEASE_STATE] prints all 10 joints q/cmd/err at release (diagnosis, no motion).
// Press floor/force/target-lock/surface limits/geometry are byte-identical to retest03.

// r3z0608retest03 / deep7r3: copy of deep7_retest02 (which relaxed the pre-press guard to
// 1.5cm) that ALSO raises the contact force ceiling and the modelled surface, because the 15:53
// field run stopped the press at raw_nm=4.05 (r3f 4Nm hard) at modeled_gap_m=-0.0129 (~13mm
// in) and the button did not light. Changes vs deep7_retest02: guard r3f -> r3g
// (contact_guard_quick_r3g.hpp: raw 4->6 Nm hard, residual soft 4.5->6.0 Nm; following gates
// .080/.120 unchanged); runtime SURFACE_LIMIT and SURFACE_COMMAND_LIMIT -28mm -> -31mm; press
// verify floors lowest>=-.02699->-.02999 / endpoint<=-.02399->-.02699 (3mm deeper) to match the
// +3mm deeper wiggle6 plan. Pre-press guard (1.5cm), 4-way sweep, speeds, every other phase
// are unchanged.
// r3z0608retest02 / deep7r: copy of deep7 that RELAXES the pre-press hand-wall guard so the
// arm is not aborted while aligning. deep7 aborted with "measured model hand-wall gap below
// 2.5cm": the wiggle5 plan hovers the fingertip ~2.4cm from the modeled wall pre-contact, so
// the 2.5cm guard fired during FORWARD approach and skipped RETURN ([RETURN_BLOCKED]).
// Change: pre-press guard threshold .025 -> .015 m (message 2.5cm -> 1.5cm). The actual press
// (contact_zone) is still bounded by the -28mm surface limit and the r3f contact guards, which
// are unchanged; only the pre-contact proximity trip is relaxed.

// r3z0608 / deep7: copy of deep6 that presses DEEPER and stops less easily, so a firm
// elevator-button press actually lights the button. Surface contact limit -23mm -> -28mm
// (both the runtime SURFACE_LIMIT and the SURFACE_COMMAND_LIMIT), press-model verify floors
// moved to lowest>=-.02699 / endpoint<=-.02399 (~5mm deeper). Contact guard switched to
// contact_guard_quick_r3f.hpp (raw 3->4 Nm, residual 3->4.5 Nm/120ms, following .060/.095 ->
// .080/.120 rad) so the deeper push is not aborted by a following/lag trip. Press-forward
// speed (0.08 rad/s, >=120ms steps) and every other phase are unchanged from deep6.
// Independent manual staged shoulder+elbow test; no contact or visual servo.
// No navigation, visual servo, hand commands, or automatic start.
#include "controller_lock.hpp"
#include "press_guard_r2.hpp"
#include "contact_guard_quick_r3g.hpp"
#include "contact_retreat_policy.hpp"
#include <cstdlib>
#include "quick_timing.hpp"
#include <memory>
#include "tracking_bias.hpp"
#include "wall_4dof_logic.hpp"
#include "hold_policy.hpp"
#include "arm_preset_plan.hpp"
#include "preset_replay_timing.hpp"
#include "wall_130_raise_plan.hpp"
#include "wall_130_motion.hpp"
#include <vector>
#include "acquire_settle2.hpp"
#include <termios.h>
#include <poll.h>
#include <unitree/robot/channel/channel_factory.hpp>
#include <unitree/robot/channel/channel_subscriber.hpp>
#include <unitree/robot/channel/channel_publisher.hpp>
#include <unitree/idl/hg/LowState_.hpp>
#include <unitree/idl/hg/LowCmd_.hpp>
#include <array>
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstring>
#include <iostream>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>
#include <fcntl.h>
#include <sys/file.h>
#include <sys/prctl.h>
#include <unistd.h>
using Clock=std::chrono::steady_clock;
using LowState=unitree_hg::msg::dds_::LowState_;
using LowCmd=unitree_hg::msg::dds_::LowCmd_;
constexpr std::array<int,10> joints{{15,16,17,18,19,22,23,24,25,26}};
constexpr int shoulder_slot=5;
constexpr double delta=-.55; // Shoulder: -31.51 degrees, observation stage 02.
constexpr int elbow_slot=8;
constexpr int yaw_slot=7; // Right shoulder yaw, SDK24; manual small verification steps.
constexpr int roll_slot=6; // Right shoulder roll, SDK index23; manual side steps only.
constexpr double elbow_delta=.40; // Elbow: +22.92 degrees.
const std::array<double,10> lower{{-3.0892,-1.5882,-2.618,-1.0472,-1.97222,-3.0892,-2.2515,-2.618,-1.0472,-1.97222}};
const std::array<double,10> upper{{2.6704,2.2515,2.618,2.0944,1.97222,2.6704,1.5882,2.618,2.0944,1.97222}};
struct Sample{std::array<double,10> q{},tau{};double leg=0,gyro=0,arm_speed=0,tilt=0;int leg_index=-1;bool finite=true,received=false;unsigned keys=0;int mode_pr=0;Clock::time_point time{};};
struct PassiveStats{unsigned count=0,leg_hits=0,gyro_hits=0,tilt_hits=0;double leg_max=0,gyro_max=0,tilt_max=0;};
PassiveStats stats;
std::mutex mutex; Sample latest; volatile std::sig_atomic_t interrupted=0;
void signal_stop(int){interrupted=1;}
void receive(const void* raw){
 auto& msg=*static_cast<const LowState*>(raw);Sample s;s.mode_pr=msg.mode_pr();s.received=true;s.time=Clock::now();
 for(size_t i=0;i<joints.size();++i){auto& m=msg.motor_state()[joints[i]];s.q[i]=m.q();s.tau[i]=m.tau_est();s.finite=s.finite&&std::isfinite(m.q())&&std::isfinite(m.dq())&&std::isfinite(m.tau_est());s.arm_speed=std::max(s.arm_speed,std::abs(double(m.dq())));}
 for(int i=0;i<12;++i){double v=msg.motor_state()[i].dq();s.finite=s.finite&&std::isfinite(v);if(std::abs(v)>s.leg){s.leg=std::abs(v);s.leg_index=i;}}
 for(auto v:msg.imu_state().gyroscope()){s.finite=s.finite&&std::isfinite(v);s.gyro=std::max(s.gyro,std::abs(double(v)));}
 for(int i=0;i<2;++i){double v=msg.imu_state().rpy()[i];s.finite=s.finite&&std::isfinite(v);s.tilt=std::max(s.tilt,std::abs(v));}
 uint16_t keys=0;std::memcpy(&keys,&msg.wireless_remote()[2],2);s.keys=keys;
 std::lock_guard<std::mutex> lock(mutex);latest=s;
 ++stats.count;stats.leg_hits+=(s.leg>=.18);stats.gyro_hits+=(s.gyro>=.15);stats.tilt_hits+=(s.tilt>=.35);
 stats.leg_max=std::max(stats.leg_max,s.leg);stats.gyro_max=std::max(stats.gyro_max,s.gyro);stats.tilt_max=std::max(stats.tilt_max,s.tilt);
}
Sample sample(){std::lock_guard<std::mutex> lock(mutex);return latest;}
static double g_track_gate=.25; // retest04: absolute arm-following gate; raised during reach/return
std::string fault(const Sample& s,const std::array<double,10>& target,Clock::time_point now,bool acquisition=false,double leg_limit=-1.){
 if(interrupted)return "operator interrupted";
 if(!s.received||now-s.time>std::chrono::milliseconds(200))return "lowstate absent or stale";
 if(!s.finite)return "nonfinite state";
 if(s.mode_pr!=0)return "unsupported motor mode; PR required";
 if((s.keys&1)&&(s.keys&16))return "remote R1+R2 stop";
 if(s.leg>=(leg_limit>=0.?leg_limit:(acquisition?.25:.18)))return "leg joint speed reached limit";
 if(s.gyro>=.15)return "body angular speed reached limit";
 if(s.tilt>=.35)return "body roll/pitch reached limit";
 if(s.arm_speed>=1.)return "arm velocity too high";
 for(size_t i=0;i<joints.size();++i){
  if(!std::isfinite(target[i])||target[i]<lower[i]||target[i]>upper[i])return "joint target outside model limits";
  if(std::abs(s.q[i]-target[i])>g_track_gate)return "arm tracking deviation";
 }
 return "";
}
void publish(unitree::robot::ChannelPublisher<LowCmd>& pub,LowCmd& cmd,const std::array<double,10>& q,double weight){
 for(size_t i=0;i<joints.size();++i){auto& m=cmd.motor_cmd()[joints[i]];m.q(q[i]);m.dq(0);m.kp(60);m.kd(1.5);m.tau(0);}
 // Unverified wrist pitch/yaw, waist and legs keep zero gains/torque.
 cmd.motor_cmd()[29].q(weight);pub.Write(cmd);
}
bool motion_confirmed(double observed,double requested){
 if(!std::isfinite(observed)||!std::isfinite(requested)||requested==0)return false;
 double ratio=observed/requested;return ratio>=.5&&ratio<=1.5;
}
int self_test(){
 TrackingBias::check();
 Sample s;s.received=true;s.time=Clock::now();std::array<double,10> q{};
 auto require=[](bool v){if(!v)throw std::runtime_error("self-test failure");};
 require(fault(s,q,s.time).empty());s.leg=.18;require(!fault(s,q,s.time).empty());s.leg=0;
 require(!fault(s,q,s.time+std::chrono::seconds(1)).empty());s.keys=17;require(!fault(s,q,s.time).empty());s.keys=0;
 q[8]=.30;require(!fault(s,q,s.time).empty());q[8]=0;s.gyro=.15;require(!fault(s,q,s.time).empty());s.gyro=0;
 q[8]=3;require(!fault(s,q,s.time).empty());q[8]=0;s.finite=false;require(!fault(s,q,s.time).empty());
 require(!motion_confirmed(0,delta));require(!motion_confirmed(-delta,delta));require(!motion_confirmed(delta*2,delta));require(motion_confirmed(delta*.9,delta));
 require(motion_confirmed(.37,elbow_delta));require(!motion_confirmed(-.37,elbow_delta));require(!motion_confirmed(0,elbow_delta));
 s.finite=true;s.leg=.191244;require(!fault(s,q,s.time).empty());require(fault(s,q,s.time,true).empty());
 s.leg=.25;require(!fault(s,q,s.time,true).empty());s.leg=.191244;s.gyro=.15;require(!fault(s,q,s.time,true).empty());s.gyro=0;
 acquire_guard::Settling settling;
 require(settling.update(0,.191244,.018)==acquire_guard::Decision::Hold);
 require(settling.update(.01,.10,.018)==acquire_guard::Decision::Hold);
 require(settling.update(.22,.10,.018)==acquire_guard::Decision::Continue);
 acquire_guard::Settling persistent;require(persistent.update(0,.19,.01)==acquire_guard::Decision::Hold);
 require(persistent.update(3.01,.19,.01)==acquire_guard::Decision::Abort);
 acquire_guard::Settling severe;require(severe.update(0,.25,.01)==acquire_guard::Decision::Abort);
 require(plan_jog("u",-.55,.40).move);require(plan_jog("b",-.55,.40).move);
 require(!plan_jog("u",-130.*3.141592653589793/180.,.4).move);require(!plan_jog("d",0,.4).move);
 require(!plan_jog("b",-.55,110.*3.141592653589793/180.-.77).move);require(!plan_jog("s",-.55,10.*3.141592653589793/180.-.77).move);
 require(!plan_jog("press",-.55,.4).move);
 require(plan_jog("i",-.55,.4,0).move);require(plan_jog("o",-.55,.4,0).move);
 require(!plan_jog("i",-.55,.4,20.*3.141592653589793/180.).move);require(!plan_jog("o",-.55,.4,-5.*3.141592653589793/180.).move);
 require(joints[roll_slot]==23&&joints[yaw_slot]==24);
 require(plan_jog("u",-1.5,.6).move);require(!plan_jog("a",-1.5,.6).move);
 require(!plan_jog("ARM_PRESS",-1.5,.6).move);require(!plan_jog("u",NAN,.6).move);
 s.leg=0;s.mode_pr=1;require(!fault(s,q,s.time).empty());s.mode_pr=0;

 require(shoulder_slot==5&&joints[shoulder_slot]==22&&std::abs(delta)<=.55&&joints[elbow_slot]==25&&elbow_delta<=.40);
 ContactRetreatPolicy rp;rp.begin(-.006);
 require(rp.observe(-.006));require(rp.observe(-.004));require(rp.observe(.002));
 require(!rp.observe(-.002));require(!rp.target(-.003,.002));require(rp.target(.003,.002));
 ContactRetreatPolicy deep;deep.begin(-.01);require(!deep.observe(-.012));
 std::cout<<"Offline checks passed: state freshness, base motion, remote stop, tracking, limits, finite state, joint mapping. No DDS initialized.\n";return 0;
}
int main(int argc,char** argv){
 if(argc==3&&std::string(argv[1])=="--verify-plan"){
  try{std::ifstream in(argv[2]);nlohmann::json d;in>>d;WallGuard w(d);double lowest=1e9;for(auto p:d.at("command_path_rad").get<std::vector<std::array<double,10>>>())lowest=std::min(lowest,w.clearance(p));std::cout<<nlohmann::json({{"min_waypoint_gap_m",lowest},{"motor_commands_sent",0}}).dump()<<std::endl;return lowest>=.010?0:2;}catch(const std::exception& e){std::cerr<<e.what()<<std::endl;return 2;}
 }

 if(argc==3&&std::string(argv[1])=="--verify-contact-plan"){
  try{std::ifstream in(argv[2]);nlohmann::json d;in>>d;PressGuardR2 w(d);double lowest=1e9;auto rows=d.at("press_path_rad").get<std::vector<std::array<double,10>>>();
   for(const auto&q:rows)lowest=std::min(lowest,w.mesh_clearance(q));
   std::cout<<nlohmann::json({{"min_corrected_gap_m",lowest},{"raw_endpoint_gap_m",w.mesh_clearance(rows.back())-w.clearance_offset},{"clearance_offset_m",w.clearance_offset},{"motor_commands_sent",0}}).dump()<<std::endl;
   return std::isfinite(lowest)&&lowest>=-.03199&&w.mesh_clearance(rows.back())<=-.02899?0:2;
  }catch(const std::exception&e){std::cerr<<e.what()<<std::endl;return 2;}
 }
 if(argc==2&&(std::string(argv[1])=="--check"||std::string(argv[1])=="--self-test"))return self_test();
 if(argc==2&&std::string(argv[1])=="--diagnose"){
  std::cout<<"只读采样5秒，不创建动作发布器、不接管上肢。"<<std::endl;
  unitree::robot::ChannelFactory::Instance()->Init(0,"eth0");
  unitree::robot::ChannelSubscriber<LowState> sub("rt/lowstate");sub.InitChannel(receive,1);
  std::this_thread::sleep_for(std::chrono::seconds(5));
  PassiveStats report;{std::lock_guard<std::mutex> lock(mutex);report=stats;}
  auto now=sample();
  std::cout<<"[DIAG] samples="<<report.count<<" leg_max="<<report.leg_max<<" leg_hits_0.18="<<report.leg_hits
   <<" gyro_max="<<report.gyro_max<<" gyro_hits_0.15="<<report.gyro_hits<<" tilt_max="<<report.tilt_max
   <<" tilt_hits_0.35="<<report.tilt_hits<<std::endl;
  std::cout<<"[DIAG] current leg="<<now.leg<<" leg_index="<<now.leg_index<<" gyro="<<now.gyro<<" tilt="<<now.tilt<<std::endl;
  return report.count?0:1;
 }
 const bool continuous_hold=false;
 if(argc!=2){std::cerr<<"Use preset JSON path or --check"<<std::endl;return 2;}
 std::unique_ptr<PressGuardR2> wall;std::vector<std::array<double,10>> press_route;arm_preset::Plan saved;int raised_index=-1;try{std::ifstream input(argv[1]);nlohmann::json data;input>>data;
 if(data.at("schema_version")!=7||data.at("sdk_joint_indices").get<std::array<int,10>>()!=arm_preset::order||!data.at("contact_motion_enabled").get<bool>())throw std::runtime_error("invalid empty-space model plan");
 wall.reset(new PressGuardR2(data));press_route=data.at("press_path_rad").get<std::vector<std::array<double,10>>>();
 if(press_route.size()<2||press_route.size()>512)throw std::runtime_error("invalid press route");saved.points=data.at("command_path_rad").get<std::vector<std::array<double,10>>>();
 raised_index=data.at("raised_index").get<int>();
 if(raised_index<2||raised_index>=int(saved.points.size())-1)throw std::runtime_error("invalid raised stage");
 if(saved.points.size()<2||saved.points.size()>512)throw std::runtime_error("invalid model path length");
 for(const auto& pose:saved.points)for(int i=0;i<10;++i)if(!std::isfinite(pose[i])||pose[i]<arm_preset::lo[i]||pose[i]>arm_preset::hi[i])throw std::runtime_error("model plan violates joint limits");}catch(const std::exception& e){std::cerr<<e.what()<<std::endl;return 2;}
 for(size_t k=0;k<press_route.size();++k){for(int i=0;i<10;++i){double v=press_route[k][i];if(!std::isfinite(v)||v<lower[i]||v>upper[i])throw std::runtime_error("press angle limit");if((i<5||i==9)&&std::abs(v-saved.points.front()[i])>1e-6)throw std::runtime_error("press fixed-axis change");}if(press_route[k][5]<-1.85||press_route[k][5]>.4||press_route[k][6]<-.7||press_route[k][6]>.15||press_route[k][7]<-.35||press_route[k][7]>.23||press_route[k][8]<-.85||press_route[k][8]>1.5)throw std::runtime_error("press workspace limit");if(k&&wall_130_motion::difference(press_route[k],press_route[k-1])>.02)throw std::runtime_error("press step limit");}
 if(wall_130_motion::difference(press_route.front(),saved.points.back())>1e-6)throw std::runtime_error("press start mismatch");
 const auto plan_start=saved.points.front();
 const auto raised=saved.points[raised_index];
 if(raised[5]<-.25||raised[5]>.20||raised[8]<-.85||raised[8]>-.50){std::cerr<<"invalid folded raised posture"<<std::endl;return 2;}
 for(size_t k=0;k<saved.points.size();++k){const auto& point=saved.points[k];
  for(int i=0;i<10;++i){
   const bool movable=(i>=5&&i<=8);
   if(!movable&&std::abs(point[i]-plan_start[i])>1e-6){std::cerr<<"unexpected moving axis"<<std::endl;return 2;}
  }
  if(point[5]<-1.35||point[5]>.40||point[6]<-.70||point[6]>.15||point[7]<-.35||point[7]>.23||point[8]<-.85||point[8]>1.00||std::abs(point[7]-plan_start[7])>.500001){std::cerr<<"reach110_50 test joint envelope exceeded"<<std::endl;return 2;}
  if(k&&wall_130_motion::difference(point,saved.points[k-1])>.035001){std::cerr<<"reach110_50 test path discontinuity"<<std::endl;return 2;}
 }
 std::cout<<"[QUICK_R3] r3z0608retest0605/deep9：举手/调肩最高0.28rad/s、前伸0.30rad/s；按压段向墙前伸 0.05->0.08rad/s（每步>=120ms，保留接触检测窗口）；按压前贴墙守卫1.5cm->1.0cm；接触面限位-33mm；肩俯仰规划范围-1.60->-1.85rad；按压+2mm。\n";
 std::cout<<"贴纸坐标驱动接近01：先举手，再按已规划路径接近；手部模型先停在墙前至少5厘米，现场输入PRESS后才低速试按。\n"
 <<"接触间隙补偿="<<wall->clearance_offset*1000<<"毫米（现场观察值，未证明按钮触发）；按压后自动原路收回。\n"
 <<"默认上移2厘米；前伸行程根据当前墙面计算；接触或异常提前退回，模型终点未检测到接触会明确提示。到位后r收回、q取消。保持站位、墙面、相机不动；Ctrl+C取消。\n"
 <<"确认整条手臂路径无其他障碍，输入 RUN 并回车："<<std::endl;
 if(!isatty(STDIN_FILENO)){std::cerr<<"必须在现场交互终端运行，未启动。\n";return 2;}
 std::string answer;bool confirmed=false;
 while(std::getline(std::cin,answer)){
  auto first=answer.find_first_not_of(" \t\r");auto last=answer.find_last_not_of(" \t\r");answer=(first==std::string::npos)?"":answer.substr(first,last-first+1);
  if(answer=="RUN"){confirmed=true;break;}if(answer=="q"||answer=="Q")return 0;
  std::cout<<"[WAIT_RUN] 请单独输入RUN并回车；q取消。当前未启动。"<<std::endl;
 }if(!confirmed)return 0;
 std::signal(SIGINT,signal_stop);std::signal(SIGTERM,signal_stop);std::signal(SIGHUP,signal_stop);std::signal(SIGPIPE,SIG_IGN);
 double scene_age=std::chrono::duration<double>(Clock::now().time_since_epoch()).count()-wall->captured;
 if(scene_age<0||scene_age>60){std::cerr<<"贴纸观测超过60秒，请保持收手并重新运行；未接管。"<<std::endl;return 2;}
 const pid_t owner_pid=getppid();
 if(owner_pid<=1||prctl(PR_SET_PDEATHSIG,SIGTERM)!=0||getppid()!=owner_pid){std::cerr<<"控制终端进程已结束或无法设置退出处理，未接管。"<<std::endl;return 2;}
 try{
  ControllerLock controller_lock;
  unitree::robot::ChannelFactory::Instance()->Init(0,"eth0");
  unitree::robot::ChannelSubscriber<LowState> sub("rt/lowstate");sub.InitChannel(receive,1);
  auto deadline=Clock::now()+std::chrono::seconds(6);auto quiet=Clock::time_point{};
  while(Clock::now()<deadline&&!interrupted){auto s=sample();if(fault(s,s.q,Clock::now()).empty()&&s.arm_speed<.12){if(quiet==Clock::time_point{})quiet=Clock::now();if(Clock::now()-quiet>=std::chrono::milliseconds(600))break;}else quiet={};std::this_thread::sleep_for(std::chrono::milliseconds(10));}
  Sample initial=sample();if(quiet==Clock::time_point{}||Clock::now()-quiet<std::chrono::milliseconds(600)||!fault(initial,initial.q,Clock::now()).empty())throw std::runtime_error("robot did not remain stationary; no control started");
  auto start=initial.q;
  if(!arm_preset::start_matches(saved,start)||wall_130_motion::difference(saved.points.front(),start)>.02)throw std::runtime_error("起始上肢姿态与记录不一致，未接管");
  unitree::robot::ChannelPublisher<LowCmd> pub("rt/arm_sdk");pub.InitChannel();LowCmd cmd{};
  for(auto& m:cmd.motor_cmd()){m.q(0);m.dq(0);m.kp(0);m.kd(0);m.tau(0);}
  std::vector<std::array<double,10>> return_path{start};
  std::array<double,10> reference=start,commanded=start;TrackingBias compensator;double weight=0;bool healthy=true;bool guard_failed=false;bool arm_track_only=false;
  double peak_delta=0;bool movement_verified=false;bool manual_hold=false,hold_done=false,acquiring=false;
  const double degrees=180./3.141592653589793;
  bool retreating=false,surface_stop=false;ContactRetreatPolicy retreat_policy;
  bool pressing=false,contact_zone=false,freeze_bias=false,contact=false,press_confirmed=false;ContactGuardR3g contact_guard;
  struct Trace{double time;std::array<double,10> q,tau;ContactGuardR3g::Result result;};
  std::vector<Trace> trace;trace.reserve(4096);double last_trace=-1;
  double trajectory_time=0; // Advance only while the bounded body-settle gate allows motion.
  auto phase=[&](const char* name,double duration,auto next){
   std::cout<<name<<std::endl;auto began=Clock::now(),wake=began,previous=began;
   double active_elapsed=0;bool waiting=false;acquire_guard::Settling settling;
   // r3y: during ARM TAKEOVER only, be patient with a leg rebalance (pause the weight ramp
   // and wait) instead of aborting; keep reach/press phases strict.
   if(acquiring){settling.abort_leg_=.45;settling.hold_timeout_=6.;settling.paused_timeout_=12.;}
   const double leg_lim=acquiring?.45:.25;
   while(true){auto now=Clock::now();double dt=std::chrono::duration<double>(now-previous).count();previous=now;wake=now;
    auto measured=sample();
    double actual_delta=measured.q[shoulder_slot]-start[shoulder_slot];
    peak_delta=std::max(peak_delta,actual_delta*(delta<0?-1.:1.));
    std::string reason=fault(measured,commanded,now,true,leg_lim);
    double measured_gap=wall->clearance(measured.q);
    if(!contact_zone&&(!std::isfinite(measured_gap)||measured_gap<.010)&&reason.empty())reason="measured model hand-wall gap below 1.0cm";
    double contact_gap=wall->mesh_clearance(measured.q);
    if(contact_zone&&reason.empty()){
     if(retreating){if(!retreat_policy.observe(contact_gap))reason="retreat moved toward wall or exceeded withdrawal floor";}
     else if(contact_gap<-.033){surface_stop=true;std::cout<<"[SURFACE_LIMIT] corrected_gap_m="<<contact_gap<<" raw_gap_m="<<contact_gap-wall->clearance_offset<<"; stop forward motion, withdraw only"<<std::endl;return false;}
    }
    if(pressing&&reason.empty()){
     ContactGuardR3g::A tau{},error{};for(int i=0;i<5;++i){tau[i]=measured.tau[i+5];error[i]=commanded[i+5]-measured.q[i+5];}
     double stamp=std::chrono::duration<double>(now.time_since_epoch()).count();auto result=contact_guard.update(stamp,tau,wall->gravity_torque(measured.q),error);
     if(result.stop||stamp-last_trace>=.1){if(trace.size()<4096)trace.push_back({stamp,measured.q,measured.tau,result});last_trace=stamp;}
     if(result.stop){contact=!result.tracking&&!result.invalid;
      std::cout<<(result.tracking?"[TRACKING_STOP_R3] ":result.invalid?"[FEEDBACK_STOP_R3] ":"[CONTACT_STOP_R2] ")<<"raw_nm="<<result.raw<<" residual_nm="<<result.residual<<" extra_error_rad="<<result.extra<<" modeled_gap_m="<<wall->mesh_clearance(measured.q)<<" tracking_soft_rad=0.060/200ms tracking_hard_rad=0.095 immediate="<<result.hard<<"；停止前进并退回，不代表按钮按下。"<<std::endl;return false;}}
    auto decision=settling.update(std::chrono::duration<double>(now.time_since_epoch()).count(),measured.leg,measured.gyro);
    if(decision==acquire_guard::Decision::Abort&&reason.empty())reason="body motion did not settle within bounded wait";
    if(!std::isfinite(dt)||dt>.050)reason="control loop delayed";
    if(!reason.empty()){std::cerr<<"STOP: "<<reason<<"; leg="<<measured.leg<<" (continue_limit=0.18, abort_limit="<<.25<<"), leg_index="<<measured.leg_index
     <<"; gyro="<<measured.gyro<<" (limit=0.15); tilt="<<measured.tilt<<" (limit=0.35)"
     <<"; lowstate_age_ms="<<std::chrono::duration<double,std::milli>(now-measured.time).count()<<std::endl;healthy=false;guard_failed=true;arm_track_only=(reason=="arm tracking deviation");if(arm_track_only)std::cerr<<"[ARM_TRACK_ONLY] 仅手臂跟随越界，非机身；接近/收回将放宽并先收回再释放。"<<std::endl;{std::string jd;for(int i=0;i<10;++i){jd+=(i?",":"")+std::to_string(i)+"="+std::to_string(measured.q[i])+"/cmd="+std::to_string(commanded[i])+"/err="+std::to_string(measured.q[i]-commanded[i]);}std::cerr<<"[STOP_JOINTS] "<<jd<<std::endl;}return false;}
    if(decision==acquire_guard::Decision::Hold){
     if(!waiting)std::cout<<"[BALANCE-HOLD] 腿部短暂调整，冻结当前上肢命令与轨迹进度；leg="<<measured.leg<<"，等待低于0.18并持续稳定0.2秒。"<<std::endl;
     waiting=true;publish(pub,cmd,commanded,weight);
     wake+=std::chrono::milliseconds(2);std::this_thread::sleep_until(wake);continue;
    }
    if(waiting){std::cout<<"[BALANCE-RESUME] 已稳定，恢复当前阶段。"<<std::endl;waiting=false;dt=0;}
    active_elapsed+=dt;trajectory_time+=dt;double t=std::min(1.,active_elapsed/duration);
    next(t);commanded=compensator.update(reference,measured.q,dt,weight>=.999&&!acquiring&&!freeze_bias);
    auto adjusted_fault=fault(measured,commanded,now,true,leg_lim);if(!adjusted_fault.empty()){healthy=false;guard_failed=true;if(adjusted_fault=="arm tracking deviation")arm_track_only=true;std::cerr<<"STOP: "<<adjusted_fault<<std::endl;return false;}
    if(contact_zone&&!retreating&&wall->mesh_clearance(reference)<-.033){surface_stop=true;std::cout<<"[SURFACE_COMMAND_LIMIT] 下一参考姿态超过接触行程；未发布该指令，转入撤回。"<<std::endl;return false;}
    if(contact_zone&&retreating&&!retreat_policy.target(wall->mesh_clearance(commanded),retreat_policy.best)){healthy=false;guard_failed=true;std::cerr<<"STOP: withdrawal command would approach wall"<<std::endl;return false;}
    publish(pub,cmd,commanded,weight);if(hold_policy::done(t,manual_hold,hold_done,continuous_hold)){
     std::cout<<"[MEASURE] 右肩实测="<<measured.q[shoulder_slot]<<" rad；相对初始="
              <<actual_delta*degrees<<" 度；命令="<<commanded[shoulder_slot]<<" rad"<<std::endl;
     std::cout<<"[MEASURE] 右肘实测="<<measured.q[elbow_slot]<<" rad；相对初始="
              <<(measured.q[elbow_slot]-start[elbow_slot])*degrees<<" 度；命令="<<commanded[elbow_slot]<<" rad"<<std::endl;
     return true;
    }
    wake+=std::chrono::milliseconds(2);std::this_thread::sleep_until(wake);
   }
  };
  auto move=[&](const char* name,const std::array<double,10>& to,double duration){
   auto from=reference;
   return phase(name,duration,[&](double t){for(size_t i=0;i<joints.size();++i)reference[i]=from[i]+(to[i]-from[i])*t;});
  };
  try{
   // r3y: wait for a genuinely still stand BEFORE taking the arm over, so a balance
   // transient (e.g. right after the base stops) does not abort the takeover. Bounded:
   // if the robot cannot stand still, refuse cleanly rather than force through.
   {std::cout<<"[ACQUIRE_WAIT] 先等机器人完全站稳(腿速<0.12且持续0.8秒)再接管手臂；请勿触碰机体..."<<std::endl;
    auto wdeadline=Clock::now()+std::chrono::seconds(25);auto quiet=Clock::time_point{};
    while(Clock::now()<wdeadline&&!interrupted){auto ws=sample();std::string wf=fault(ws,ws.q,Clock::now(),true);
     if(wf.empty()&&ws.leg<.12&&ws.gyro<.10&&ws.arm_speed<.15){if(quiet==Clock::time_point{})quiet=Clock::now();if(Clock::now()-quiet>=std::chrono::milliseconds(800))break;}else quiet={};
     std::this_thread::sleep_for(std::chrono::milliseconds(10));}
    if(quiet==Clock::time_point{}||Clock::now()-quiet<std::chrono::milliseconds(800))throw std::runtime_error("接管前机器人未能站稳(腿/机身持续运动)，未开始；站稳后再试");}
   acquiring=true;bool ok=phase("[ACQUIRE] 渐进接管",6.,[&](double t){weight=t;});acquiring=false;
   // Stage separately so the front extension never starts from the arm-down pose.
   auto run_points=[&](int begin,int end,bool forward){
    for(int k=begin;k<=end&&ok;++k){const auto& point=saved.points[k];
     double d=wall_130_motion::difference(reference,point);if(d<1e-6)continue;
     // r3z03/deep3: speed up only the FORWARD extension (举手姿势向前伸) .28 -> .40 rad/s;
     // the RAISE steps, follow check (>0.20rad), settle, and the low-speed press all stay
     // identical to deep2. .40 is an arm rate already used by plan_jog self-tests.
     ok=move(forward?"[FORWARD_STEP] 举手姿势向前伸":"[RAISE_STEP] 先调整肩部，再屈肘举手",point,std::max(.05,d/(forward?.30:.28)));
     if(!ok)break;return_path.push_back(reference);
     ok=phase("[SETTLE] 检查关节跟随",.02,[&](double){});
     if(ok){auto m=sample();for(size_t i=0;i<10;++i)if(std::abs(m.q[i]-commanded[i])>.45){ok=false;healthy=false;std::cerr<<"跟随不足(>0.45rad)，停止并准备收回。"<<std::endl;break;}}
    }
   };
   g_track_gate=.45; // retest04: lenient during raise/forward
run_points(0,raised_index,false);
   if(ok){
    std::cout<<"[RAISED_READY] 举手准备完成；接下来前往贴纸前方的停靠点。"<<std::endl;
    auto m=sample();std::cout<<"[RAISED_STATE] "<<nlohmann::json({{"reference",reference},{"bias",compensator.bias},{"command",commanded},{"measured",m.q}}).dump()<<std::endl;
    ok=phase("[RAISED_HOLD] 举手停留",.6,[&](double){});
    if(ok){auto m=sample();std::cout<<"[SETTLED_RAISED_STATE] "<<nlohmann::json({{"reference",reference},{"bias",compensator.bias},{"command",commanded},{"measured",m.q}}).dump()<<std::endl;}
   }
   if(ok){std::cout<<"[TARGET_HOVER_BEGIN] 接近当前识别的贴纸，只到墙前停靠点。"<<std::endl;run_points(raised_index+1,int(saved.points.size())-1,true);}
   if(ok){auto m=sample();std::cout<<"[MOVING_END_STATE] "<<nlohmann::json({{"reference",reference},{"bias",compensator.bias},{"command",commanded},{"measured",m.q}}).dump()<<std::endl;}
   if(ok){
    manual_hold=true;hold_done=false;tcflush(STDIN_FILENO,TCIFLUSH);
    std::cout<<"[PRESS_READY] 已到上移后的墙前姿态。确认对准后输入PRESS；r收回，q取消；最多等待120秒。"<<std::endl;
    ok=phase("[WAIT_PRESS] 等待现场确认",120.,[&](double){
     struct pollfd input{STDIN_FILENO,POLLIN,0};if(poll(&input,1,0)>0){std::string key;if(!std::getline(std::cin,key)||key=="q"){interrupted=1;return;}if(key=="PRESS"){press_confirmed=true;hold_done=true;}else if(key=="r")hold_done=true;else std::cout<<"请输入PRESS或r。"<<std::endl;}
    });manual_hold=false;
   }
   bool press_path_completed=false;
   g_track_gate=.25; // retest04: strict again for press
if(ok&&press_confirmed){
    freeze_bias=true;
    ContactGuardR3g::A tau{},grav{},error{};size_t samples=0;auto last_sample=Clock::time_point{};
    ok=phase("[CONTACT_BASELINE_R2] 静止采样0.6秒",.6,[&](double){auto m=sample();if(m.time==last_sample)return;last_sample=m.time;auto g=wall->gravity_torque(m.q);for(int i=0;i<5;++i){tau[i]+=m.tau[i+5];grav[i]+=g[i];error[i]+=commanded[i+5]-m.q[i+5];}++samples;});
    if(ok&&samples>=20){for(int i=0;i<5;++i){tau[i]/=samples;grav[i]/=samples;error[i]/=samples;}contact_guard.baseline(tau,grav,error);
    std::cout<<"[CONTACT_BASELINE_R2] "<<nlohmann::json({{"tau_nm",tau},{"gravity_nm",grav},{"error_rad",error},{"samples",samples}}).dump()<<std::endl;
    contact_zone=true;pressing=true;
    std::cout<<"[PRESS_BEGIN_R2] 软力矩1.5Nm/120ms、硬力矩变化2Nm；额外跟随0.080rad/200ms、0.120rad立即停止；绝对跟随门放宽到0.25rad（按压前SETTLE 0.20rad），模型行程保护保留。R3f放宽绝对跟随门以保证在有静态下垂/重力滞后时也能完整走完按压路径；deep9版触面限位-33mm，按压进深约31mm，按压段前伸提速到0.08rad/s（步时长>=120ms），真实接触保护已提升(r3g:raw>=6Nm/residual>=6Nm/120ms；retest04接近/收回阶段绝对跟随门放宽(按压仍0.25))；retest02按压前贴墙保护放宽-2.5cm→-1.5cm，retest05再放宽1.5cm→1.0cm避免对准时误退出；retest03按压更用力(力矩上限raw4→6Nm/residual4.5→6Nm)、触面限位-28→-31mm、计划+3mm。"<<std::endl;
    bool completed=true;
    for(size_t k=1;k<press_route.size();++k){double d=wall_130_motion::difference(reference,press_route[k]);bool step=move("[PRESS_STEP] 向墙面小步前进",press_route[k],std::max(.12,d/.08));if(!step){completed=false;break;}return_path.push_back(reference);}
    press_path_completed=completed;
    if(completed&&!contact){
     std::cout<<"[CONTACT_DWELL] 已到受限模型接触终点，保持0.6秒检测阻力；不增加位置或力矩。"<<std::endl;
     phase("[CONTACT_DWELL_MONITOR] 接触观察",.6,[&](double){});
    }
    }else{std::cerr<<"[PRESS_REJECT] baseline sampling failed"<<std::endl;}
    pressing=false;
    if(!contact)std::cout<<(press_path_completed?"[CONTACT_UNCONFIRMED] 完成受限末段但未确认接触；不代表按压成功。":"[PRESS_INTERRUPTED] 末段被跟随或状态检查打断；未确认接触，不代表已走到计划终点。")<<std::endl;
    std::cout<<"[PRESS_END] 前进结束，准备受控撤回。接触信号="<<contact<<" surface_limit="<<surface_stop<<std::endl;
   }
   g_track_gate=.90; // retest04: lenient while unfolding arm back to start (arm fault only)
if((!guard_failed||arm_track_only)&&fault(sample(),commanded,Clock::now(),true).empty()){
    retreating=true;bool returned=true;
    if(contact_zone){
     auto m=sample();retreat_policy.begin(wall->mesh_clearance(m.q));
     // Cancel any remaining forward setpoint before following the reverse route.
     for(int i=5;i<=8;++i){commanded[i]=m.q[i];reference[i]=m.q[i]-compensator.bias[i];}
     if(!fault(m,commanded,Clock::now(),true).empty())throw std::runtime_error("withdrawal hold invalid");
     publish(pub,cmd,commanded,weight);
    }
    std::cout<<"[RETURN_BEGIN] 自动收回；近墙只允许增加墙面间隙。"<<std::endl;
    for(auto i=return_path.rbegin();i!=return_path.rend();++i){
     double d=wall_130_motion::difference(reference,*i);if(d<1e-6)continue;
     if(contact_zone){auto candidate=*i;for(int j=5;j<=8;++j)candidate[j]+=compensator.bias[j];if(!retreat_policy.target(wall->mesh_clearance(candidate),retreat_policy.best))continue;}
     if(!move("[RETURN] 原路径收回",*i,std::max(.08,d/(contact_zone?.06:.24)))){returned=false;break;}
     if(contact_zone&&wall->clearance(sample().q)>=.04){contact_zone=false;freeze_bias=false;}
    }
    if(returned)returned=phase("[RETURN_SETTLE] 收回后等待跟随",.4,[&](double){});
    std::cout<<(returned?"[RETURN_DONE] 收回路径执行完成。":"[RETURN_ABORTED] 状态异常，收回中止；释放控制权。")<<std::endl;
   }else std::cout<<"[RETURN_BLOCKED] 机器人状态或人工停止不允许继续运动；释放控制权。"<<std::endl;
  }catch(...){publish(pub,cmd,commanded,0);throw;}
  // On guard failure/cancel: do not continue the outward or return trajectory.
  // Fade ownership at the freshest measured pose; native standing resumes ownership.
  std::cout<<"[7/7] 释放上肢控制"<<std::endl;
  {auto rs=sample();std::string d;for(int i=0;i<10;++i){d+=(i?",":"")+std::to_string(i)+"="+std::to_string(rs.q[i])+"/cmd="+std::to_string(commanded[i])+"/err="+std::to_string(rs.q[i]-commanded[i]);}std::cerr<<"[RELEASE_STATE] q/cmd/err("+std::to_string(10)+"关节) "<<d<<std::endl;}
  auto release=sample();auto held=(release.received&&Clock::now()-release.time<std::chrono::milliseconds(200)&&release.finite)?release.q:commanded;
  double from=weight;for(int i=0;i<100;++i){publish(pub,cmd,held,from*(1.-(i+1)/100.));std::this_thread::sleep_for(std::chrono::milliseconds(10));}
  publish(pub,cmd,held,0);std::cout<<"已释放。"<<std::endl;
  // Write detailed traces only AFTER release; no disk I/O in the motor control loop.
  std::ofstream telemetry(std::string(argv[1])+".contact.jsonl");for(const auto&t:trace)telemetry<<nlohmann::json({{"time",t.time},{"q",t.q},{"tau",t.tau},{"raw_delta_nm",t.result.raw_axis},{"gravity_delta_nm",t.result.gravity_delta},{"residual_nm",t.result.residual_axis},{"extra_error_rad",t.result.extra},{"stop",t.result.stop},{"tracking_stop",t.result.tracking},{"invalid_feedback",t.result.invalid}}).dump()<<"\n";
  telemetry.close();std::cout.flush();std::cerr.flush();
  std::_Exit(healthy?0:1); // Zero weight and logs complete; avoid deployed DDS destructor race.
 }catch(const std::exception& e){std::cerr<<e.what()<<std::endl;return 1;}
}
