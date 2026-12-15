#include "integ_wrench_compensation/tool_dynamics.hpp"
#include <algorithm>
#include <cmath>
#include <Eigen/Geometry>

namespace integ_wrench_compensation
{
void ToolDynamics::reset()
{
  last_stamp_=older_stamp_=0; last_counter_=generation_=0;
  previous_velocity_.fill(0); older_velocity_.fill(0);
}

bool ToolDynamics::update(const ToolMotionSample & s, ToolMotionResult & out, std::string & reason)
{
  out={};
  const auto reject=[&](const char * why) {reset(); reason=why; return false;};
  const auto n=names_.size();
  if (s.generation==0 || s.stamp_ns<=0 || s.position.size()!=n || s.velocity.size()!=n ||
    (feedback_acceleration_ && s.acceleration.size()!=n)) {return reject("DYNAMIC_STATE_MISSING");}
  if (generation_!=s.generation) {reset(); generation_=s.generation;}
  if (last_stamp_ && (s.stamp_ns<=last_stamp_ || s.counter<=last_counter_)) {
    return reject("DYNAMIC_SOURCE_NOT_MONOTONIC");
  }
  const double dt=static_cast<double>(s.stamp_ns-last_stamp_)*1e-9;
  if (last_stamp_ && (dt<min_dt_ || dt>max_dt_)) {return reject("DYNAMIC_SAMPLE_INTERVAL");}
  State acceleration{};
  for (std::size_t i=0;i<n;++i) {
    if (!std::isfinite(s.position[i]) || !std::isfinite(s.velocity[i]) ||
      std::abs(s.velocity[i])>speed_limit_[i]) {return reject("DYNAMIC_POSITION_OR_SPEED_INVALID");}
    if (feedback_acceleration_) {acceleration[i]=s.acceleration[i];}
    else if (older_stamp_) {
      // Nonuniform three-point backward derivative evaluated at THIS sample.
      // Fixed storage; no central difference using unavailable future samples.
      const double h=static_cast<double>(last_stamp_-older_stamp_)*1e-9;
      acceleration[i]=(2*dt+h)/(dt*(dt+h))*s.velocity[i] -
        (dt+h)/(dt*h)*previous_velocity_[i] + dt/(h*(dt+h))*older_velocity_[i];
    }
    if (!std::isfinite(acceleration[i]) || std::abs(acceleration[i])>acceleration_limit_[i]) {
      return reject("DYNAMIC_ACCELERATION_INVALID");
    }
  }
  const bool priming=!feedback_acceleration_ && !older_stamp_;
  older_velocity_=previous_velocity_;
  std::copy(s.velocity.begin(),s.velocity.end(),previous_velocity_.begin());
  older_stamp_=last_stamp_; last_stamp_=s.stamp_ns; last_counter_=s.counter;
  if (priming) {reason="DYNAMIC_PRIMING"; return false;}
  using Vec=Eigen::Vector3d;
  Eigen::Matrix3d r=Eigen::Matrix3d::Identity();
  Vec omega=Vec::Zero(), alpha=Vec::Zero(), a=Vec::Zero();
  out.stationary=true;
  for (std::size_t i=0;i<n;++i) {
    out.stationary=out.stationary && std::abs(s.velocity[i])<=stationary_speed_[i] &&
      std::abs(acceleration[i])<=stationary_acceleration_[i];
  }
  for (const auto & step : steps_) {
    const Vec offset=r*step.translation;
    a+=alpha.cross(offset)+omega.cross(omega.cross(offset));
    r=r*step.rotation;
    if (step.index<0) {continue;}
    const auto i=static_cast<std::size_t>(step.index);
    const Vec axis=r*step.axis;
    if (step.prismatic) {
      const Vec d=axis*s.position[i];
      a+=alpha.cross(d)+omega.cross(omega.cross(d))+
        2*omega.cross(axis*s.velocity[i])+axis*acceleration[i];
    } else {
      alpha+=axis*acceleration[i]+omega.cross(axis*s.velocity[i]);
      omega+=axis*s.velocity[i];
      r=r*Eigen::AngleAxisd(s.position[i],step.axis).toRotationMatrix();
    }
  }
  const Vec offset=r*tool_.com;
  const Vec com_a=a+alpha.cross(offset)+omega.cross(omega.cross(offset));
  if (!com_a.allFinite() || !alpha.allFinite() || !omega.allFinite() ||
    com_a.norm()>max_com_acceleration_ || omega.norm()>max_omega_ || alpha.norm()>max_alpha_) {
    return reject("DYNAMIC_SPATIAL_LIMIT");
  }
  const Vec ws=r.transpose()*omega, als=r.transpose()*alpha;
  const Vec force=tool_.mass*(r.transpose()*com_a);
  const Vec torque=tool_.inertia*als+ws.cross(tool_.inertia*ws)+tool_.com.cross(force);
  const Vec gravity=tool_.mass*(r.transpose()*gravity_), gravity_torque=tool_.com.cross(gravity);
  for (std::size_t i=0;i<3;++i) {
    const auto k=static_cast<Eigen::Index>(i);
    out.inertia[i]=force[k]; out.inertia[i+3]=torque[k];
    out.gravity[i]=gravity[k]; out.gravity[i+3]=gravity_torque[k];
  }
  reason.clear(); return true;
}
}  // namespace integ_wrench_compensation
