#include "force_native/bridge.hpp"
#include <charconv>
#include <algorithm>
#include <cmath>

namespace force_native {
Demand Bridge::demand(const Status & s, int64_t now) const {
  const auto field = [&s](std::string_view name) -> const std::string & {
    for (auto & item : s.values) if (item.key==name) return item.value;
    throw std::runtime_error("MISSING_STATUS:"+std::string(name));
  };
  const auto integer = [&](const char * key) {
    auto & value=field(key);
    int64_t x{};
    const auto end=value.data()+value.size();
    auto parsed=std::from_chars(value.data(),end,x);
    require(parsed.ec==std::errc{} && parsed.ptr==end && x>0, "BAD_STATUS_INTEGER");
    return x;
  };
  const auto number = [&](const char * key) {
    auto & value=field(key);
    double x{};
    const auto end=value.data()+value.size();
    auto parsed=std::from_chars(value.data(),end,x);
    require(parsed.ec==std::errc{} && parsed.ptr==end && std::isfinite(x),"BAD_STATUS_VALUE");
    return x;
  };
  Demand d;
  d.stamp=integer("source_stamp_ns"); d.session=integer("session");
  require(now>=d.stamp && now-d.stamp<std::min(ttl,age),"RPZ_SOURCE_EXPIRED");
  require(field("bias_owner")=="r6" && field("pose_synchronized")=="true" &&
          std::abs(integer("pose_stamp_ns")-d.stamp)<=sync, "RPZ_INPUT_UNQUALIFIED");
  require(field("surface_mode")==mode && field("translation_frame")==msg.frame_id, "MODE_OR_FRAME");
  V3 axis(number("pressure_axis_reference_x"), number("pressure_axis_reference_y"),
          number("pressure_axis_reference_z"));
  require((axis-model.direction).cwiseAbs().maxCoeff()<=1.51e-6,"AXIS_MISMATCH");
  const auto & phase=field("phase");
  const auto & why=field("reason");
  if (field("valve_notified")=="true") {
    d.tension=number("valve_tension_limit_n");
    require(d.tension>0 && d.tension<=tension_cap+5.1e-7,"INVALID_TENSION_LIMIT");
    d.tension=std::min(d.tension,tension_cap);
  }
  if ((phase=="ALIGNED_CANDIDATE" && (why=="STABLE_FORCE_OUTPUT_STOPPED" || why=="ALIGNED_CANDIDATE")) ||
      ((phase=="ALIGNING" || phase=="ALIGNED_CANDIDATE") && (why=="SUCTION_HOLD" || why=="RETURN_MONITOR")) ||
      (phase=="SEARCHING" && why=="SEARCH_LIMIT_HOLD" && field("search_limit_held")=="true")) return d;
  require(phase=="ALIGNING" || phase=="SEARCHING","RPZ_NOT_CORRECTING");
  if (field("output_valid")=="true") {
    require(integer("last_output_stamp_ns")==d.stamp && integer("expires_at_ns")-d.stamp==ttl,
            "EXPIRED_COMMAND");
    if (phase=="ALIGNING" && why=="VALVE_HOLD" && d.tension>0 && field("valve_hold")=="true")
      return d;
  }
  require(why=="ALIGNING","RPZ_NOT_CORRECTING");
  d.linear=number("forward_velocity_mps");
  d.angular << number("angular_velocity_roll"),number("angular_velocity_pitch"),number("angular_velocity_yaw");
  require(field("output_valid")=="true" || (field("output_valid")=="false" &&
          d.linear==0 && d.angular.isZero(0)),"INVALID_OUTPUT");
  require(std::abs(d.linear)<=linear_cap+5.1e-7 && d.angular.norm()<=angular_cap+9e-7 &&
          d.angular.z()==0, "RPZ_VELOCITY_LIMIT");
  d.linear=std::clamp(d.linear,-linear_cap,linear_cap);
  if (d.angular.norm()>angular_cap) d.angular *= angular_cap/d.angular.norm();
  return d;
}

const Suggestion & Bridge::project(const Frame & f, const Demand & d, int64_t now) {
  require(f.stamp>0 && d.stamp==f.stamp && now>=d.stamp && now-d.stamp<std::min(age,ttl),
          "STALE_OR_UNPAIRED");
  const auto p=model.project(f,d.linear,d.angular,d.tension);
  msg.source_ns=f.stamp; msg.target_ns=f.stamp+horizon; msg.valid_until_ns=f.stamp+age;
  msg.sample_counter=f.counter;
  msg.valid=true; msg.reason="VALID";
  ++msg.sequence;
  auto copy=[](auto & target, const auto & data) {
    for (size_t i=0;i<target.size();++i) target[i]=data[i];
  };
  copy(msg.q0,f.q); copy(msg.q1,p.q1); copy(msg.qdot1,p.dq);
  copy(msg.anchor_xyz,f.tcp.translation());
  copy(msg.anchor_quaternion,Eigen::Quaterniond(f.tcp.linear()).normalized().coeffs());
  copy(msg.target_xyz,p.tcp1.translation());
  copy(msg.target_quaternion,Eigen::Quaterniond(p.tcp1.linear()).normalized().coeffs());
  copy(msg.delta_xyz,p.tcp1.translation()-f.tcp.translation());
  copy(msg.delta_rpy,p.delta_rpy);
  copy(msg.linear_velocity,p.achieved.head<3>());
  copy(msg.angular_velocity,p.achieved.tail<3>());
  copy(msg.net_wrench,p.tcp_wrench);
  copy(msg.requested_twist,p.requested);
  msg.limited=p.limited;
  return msg;
}
}  // namespace force_native
