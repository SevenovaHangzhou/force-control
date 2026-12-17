// Offline only. No ROS, device access, or controller plugin. M2 is an external test dependency.
#include "motion_controller.hpp"
#include "integ_surface_alignment/core.hpp"
#include <yaml-cpp/yaml.h>
#include <algorithm>
#include <cmath>
#include <limits>
#include <iomanip>
#include <iostream>
#include <stdexcept>

namespace rt = ctrl_rolling_trajectory;
namespace sv = rt::servo;
namespace rp = integ_surface_alignment;
using sv::Time;
using sv::Values;
constexpr Time ms = 1000000;

template<class V> void read_vector(V &v) {
  for (auto &x : v) if (!(std::cin >> x)) throw std::runtime_error("bad input");
}
template<class V> void write_vector(const V &v) {
  for (double x : v) std::cout << ' ' << x;
}

rp::Params profile(const char *file, bool top) {
  const auto config = YAML::LoadFile(file)["/**"]["ros__parameters"];
  const auto p = config["policy"], f = config["forward"];
  rp::Params a;
#define READ(field) a.field = p[#field].as<double>()
  READ(gain_roll); READ(gain_pitch); READ(moment_deadband_roll); READ(moment_deadband_pitch);
  READ(axial_force_sign); READ(contact_force_on); READ(contact_force_off); READ(axial_force_min);
  READ(axial_force_max); READ(axial_force_limit); READ(lateral_force_max); READ(moment_norm_max);
  READ(aligned_moment_roll); READ(aligned_moment_pitch); READ(aligned_angular_speed);
  READ(stable_duration_s); READ(seat_average_window_s); READ(seat_peak_to_peak_n);
  READ(seat_hold_min_n); READ(seat_hold_max_n); READ(contact_loss_timeout_s);
  READ(operation_timeout_s); READ(max_dt_s); READ(wrench_lowpass_hz); READ(max_angular_speed);
  READ(max_angular_acceleration); READ(max_step_angle); READ(max_cumulative_angle);
#undef READ
  a.seat_required_windows=p["seat_required_windows"].as<unsigned>();
  auto &b=a.forward;
#define READ(field) b.field = f[#field].as<double>()
  READ(force_sign); READ(target_force_n); READ(force_deadband_n); READ(aligned_force_error_n);
  READ(force_limit_n); READ(gain_m_per_n_s); READ(max_speed_mps); READ(max_acceleration_mps2);
  READ(max_step_m); READ(max_cumulative_m); READ(max_offset_m); READ(aligned_speed_mps);
  READ(approach_offset_limit_m);
#undef READ
  b.enabled=b.stop_on_stable_force=b.continuous_search=b.cumulative_from_feedback=true;
  b.hold_on_search_limit=true;
  b.surface_mode=top ? rp::SurfaceMode::TOP_SUCTION : rp::SurfaceMode::HORIZONTAL_SIDE;
  b.estimate_top_stiffness=top;
  b.up_reference={0,0,1};
  b.axis_reference=top ? std::array<double,3>{0,0,-1} : std::array<double,3>{0,1,0};
  return a;
}

struct Bench {
  sv::MotionController controller;
  sv::Key key{1,2,3,4};
  sv::Config cfg;
  rt::JointPoint p;
  Time now=1000*ms;
  std::array<sv::Feedback,5> frames{};
  static sv::WriteResult memory(void *,Time,const rt::JointPoint &) noexcept {
    return sv::WriteResult::Confirmed;
  }

  Bench() {
    // Simulation-only limits derived from M2's Rig. Long enough for a full press.
    cfg.output=sv::Output::Mock;
    cfg.buffer.capacity=128;
    cfg.buffer.max_horizon_ns=2500*ms;
    cfg.buffer.splice_position_tolerance.fill(1e-9);
    cfg.buffer.splice_velocity_tolerance.fill(1e-9);
    for (int i=0;i<14;++i) cfg.joints[i]=(i<7?"right_joint":"left_joint")+std::to_string(i%7+1);
    cfg.joints[14]="updown";
    auto &l=cfg.limits;
    for(auto &a:l.motion.axes) a={-1,1,1,1,4,4,4,4,.01,.01};
    l.stop.deceleration.fill(4); l.stop.jerk.fill(160); l.stop.lift.back()=true;
    l.motion_jerk.fill(80); l.sample_travel.fill(.1); l.anchor_error.fill(.001);
    l.tracking_error.fill(.04); l.settled_velocity.fill(.0001);
    l.min_period_ns=ms/2; l.max_period_ns=2*ms; l.max_feedback_gap_ns=2*ms;
    l.max_source_age_ns=200*ms; l.max_feedback_age_ns=10*ms; l.settle_ns=4*ms;
#ifdef DUAL
    l.max_pair_skew_ns=2*ms;
#endif
    l.watchdog_ns=100*ms;
    cfg.trace_capacity=12000; cfg.settle_timeout_ns=500*ms;
    cfg.rolling={ms,2*ms,4*ms,200*ms,2*ms,l.stop};
    read_vector(p.positions);
    for(std::size_t i=0;i<5;++i) frames[i]={i+1,now-(4-i)*ms,p.positions,{}};
    if(!controller.configure(cfg,p,key.epoch,memory,nullptr)) throw std::runtime_error("CONFIG");
  }

  void state(int code=-1) {
    const auto s=controller.state();
    std::cout<<code<<' '<<now<<' '<<int(s.mode)<<' '<<s.received<<' '<<s.adopted<<' '
      <<s.writes<<' '<<s.first_change<<' '<<s.command_held<<' '<<s.measured_stopped<<' '
      <<s.retained<<' '<<int(s.reason)<<' '<<s.stop_id<<' '<<int(s.rolling_reason);
    write_vector(s.command.positions);
    std::cout<<std::endl;
  }
  void step(){
    now+=ms;
    const Time id=frames.back().frame+1;
    std::rotate(frames.begin(),frames.begin()+1,frames.end());
    auto &f=frames.back();
    f.frame=id; f.stamp_ns=now;
    read_vector(f.position); read_vector(f.velocity);
    state(controller.update(now,f)?-1:-2);
  }
  void send(){
    Time seq,stamp,expiry,permit;
    std::cin>>seq>>stamp>>expiry>>permit;
    sv::ServoInput x;
    x.key=key; x.retain_task=true;
    x.permission={key.owner,key.epoch,key.epoch,5,6,7,8,permit,15000*ms,{},{}};
    x.permission.lower.fill(-.98); x.permission.upper.fill(.98);
    x.target={key.owner,key.epoch,key.epoch,permit,seq,seq,stamp,expiry,frames.back().frame,
              {},frames.back().position,5,6,7,8};
    for (int i=0;i<7;++i) std::cin>>x.names[i]>>x.target.velocity[i];
    read_vector(x.target.measured_anchor);
    state(int(controller.servo(x,frames.data(),frames.size(),now)));
  }
#ifdef DUAL
  sv::Side side=sv::Side::None;
  void pair(){
    Time seq,expiry;
    std::cin>>seq>>expiry;
    sv::ServoInput x;
    x.key=key; x.retain_task=true;
    auto &p=x.permission;
    p={key.owner,key.epoch,key.epoch,5,6,7,8,9,15000*ms,{},{}};
    p.lower.fill(-.98); p.upper.fill(.98);
    p.group=sv::Group::IndependentBoxes;
    p.hold_timeout_ns=cfg.settle_timeout_ns;
    auto &t=x.target;
    t={key.owner,key.epoch,key.epoch,9,seq,seq,now,expiry,frames.back().frame,
       {},frames.back().position,5,6,7,8};
    if(side!=sv::Side::None) t.hold_id=42;
    for(Time i=0;i<2;++i){
      p.bindings[i]={1+i,20+i,30+i,p.valid_until_ns};
      auto &f=t.sources[i];
      f={1+i,20+i,30+i,seq,now,expiry,
         side==(i?sv::Side::Left:sv::Side::Right)?sv::Stage::Holding:sv::Stage::Tracking};
      std::cin>>f.sequence>>f.stamp_ns;
    }
    for(int i=0;i<14;++i) std::cin>>x.names[i]>>t.velocity[i];
    state(int(controller.servo(x,frames.data(),frames.size(),now)));
  }
#endif
  void trace(){
    sv::ExecutedTrace tr;
    const auto s=controller.state();
    if(!controller.trace(key,tr) || tr.shadow || !tr.complete || !s.complete || !s.retained ||
       !(tr.key==key) || tr.names!=cfg.joints || tr.trace_id!=s.trace_id ||
       tr.last_write!=s.writes || tr.last_write!=tr.samples.size() || s.predictions!=0 ||
       !s.command_held || !s.measured_stopped || s.stop!=sv::Stop::Finish)
      throw std::runtime_error("NO_CONFIRMED_TRACE");
    std::cout<<tr.trace_id<<' '<<s.stop_id<<' '<<tr.last_write;
    write_vector(s.actual); std::cout<<'\n';
    for (const auto &row:tr.samples){
      std::cout<<row.write_sequence<<' '<<row.relative_ns;
      write_vector(row.reference.positions); write_vector(row.reference.velocities);
      std::cout<<'\n';
    }
    std::cout.flush();
  }
  void rolling(bool handoff){
    sv::RollingInput x;
    x.key=key;
    if (handoff) {
      ++x.key.epoch;
      x.sequence=1; x.replace_ns=now+10*ms; x.final=true;
    } else {
      std::cin>>x.sequence>>x.replace_ns>>x.final;
    }
    unsigned n; std::cin>>n;
    if(n<2 || n>128) throw std::runtime_error("BAD_SIZE");
    x.points.resize(n);
    for(auto &k:x.points){
      std::cin>>k.time_ns;
      read_vector(k.positions); read_vector(k.velocities);
    }
    const auto q=controller.state().command.positions;
    state(int(handoff ? controller.handoffRolling(key,q,x,frames.data(),frames.size(),now)
                      : controller.rolling(x,frames.data(),frames.size(),now)));
  }
};

int main(int argc,char **argv){
  try {
#ifdef DUAL
    if(argc<3 || argc>5) return 2;
    const std::string period=argc==5 ? argv[4] : "20";
    if(period!="20" && period!="10" && period!="5") return 2;
    const double step=std::stoi(period)*.001;
    const std::string policy=argc>=4 ? argv[3] : "pressure";
    if(policy!="pressure" && policy!="joint" && policy!="response") return 2;
#else
    if(argc!=3) return 2;
    const double step=.02;
#endif
    std::cout<<std::setprecision(17);
    Bench b;
    auto params=profile(argv[1],std::string(argv[2])=="top");
#ifdef DUAL
    if(policy!="pressure"){
      params.forward.stop_on_stable_force=false;
      params.seat_average_window_s=0;
      params.seat_required_windows=1;
      params.seat_hold_min_n.reset(); params.seat_hold_max_n.reset();
      params.moment_deadband_roll=params.moment_deadband_pitch=.015;
      params.aligned_moment_roll=params.aligned_moment_pitch=.04;
      // Only the ten-pad response fixture changes its angular speed budget.
      if(policy=="response"){
        params.max_angular_speed=12.25*std::acos(-1.)/180.;
        // Leave rounding room for the rotated TCP vector at saturation.
        params.max_step_angle=params.max_angular_speed*step*(1.-8.*std::numeric_limits<double>::epsilon());
      }
      params.gain_roll=policy=="response" ? .8 : .15;
      params.gain_pitch=policy=="response" ? .4 : .15;
    }
    rp::Core second(params);
    rp::Input other{};
    other.session_tared=true;
#endif
    rp::Core primary(params);
    rp::Input first{};
    first.session_tared=true;
    b.state();
    std::string cmd;
    while(std::cin>>cmd){
      auto *selected=&primary;
      auto *input=&first;
#ifdef DUAL
      if(cmd=="left"){std::cin>>cmd; selected=&second; input=&other;}
      if(cmd=="angular_limits"){
        std::cout<<params.max_angular_speed<<' '<<params.max_step_angle<<std::endl;
        continue;
      }
      if(cmd=="pair"){b.pair();continue;}
      if(cmd=="hold"){
        int id; std::cin>>id;
        b.side=sv::Side(id);
        b.state(int(b.controller.holdSide(b.key,b.side,42)));
        continue;
      }
      if(cmd=="ack"){
        auto h=b.controller.state().hold;
        std::cout<<int(h.side)<<' '<<h.request_id<<' '<<h.command_held<<' '
                 <<h.measured_stopped<<' '<<h.confirmed_ns<<std::endl;
        continue;
      }
#endif
      auto &core=*selected;
      auto &in=*input;
      if(cmd=="tick") b.step();
      else if(cmd=="send") b.send();
      else if(cmd=="stop") b.state(int(b.controller.stop(b.key,37)));
      else if(cmd=="revoke") b.state(int(b.controller.stop(b.key,38,true)));
      else if(cmd=="can_handoff") {
        sv::ExecutedTrace trace;
        const auto s=b.controller.state();
        const bool eligible=b.controller.trace(b.key,trace) && s.stop==sv::Stop::Finish &&
          s.command_held && s.measured_stopped && s.complete && s.retained &&
          trace.complete && !trace.shadow;
        std::cout<<eligible<<std::endl;
      }
      else if(cmd=="trace") b.trace();
      else if(cmd=="handoff" || cmd=="window") b.rolling(cmd=="handoff");
      else if(cmd=="start"){
        read_vector(in.orientation_xyzw); read_vector(in.position_reference);
        std::cout<<core.start(0.,in.orientation_xyzw,in.position_reference)<<std::endl;
      } else if(cmd=="force"){
        in.dt=step; in.now+=in.dt;
        read_vector(in.orientation_xyzw); read_vector(in.position_reference); read_vector(in.wrench);
        in.forward_force_n=rp::project_forward_force(params.forward,in.orientation_xyzw,in.wrench);
        auto r=core.step(in);
        std::cout<<rp::phase_name(r.phase)<<' '<<r.reason<<' '<<r.emit<<' '<<r.forward_velocity_mps;
        write_vector(r.angular_velocity);
        std::cout<<' '<<r.seat_mean_force_n.value_or(0.)<<std::endl;
      } else return 3;
    }
  } catch(const std::exception &e){ std::cerr<<e.what()<<'\n';return 4; }
}
