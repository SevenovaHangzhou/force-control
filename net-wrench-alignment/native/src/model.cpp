#include "force_native/model.hpp"
#include <Eigen/Cholesky>
#include <Eigen/SVD>
#include <algorithm>
#include <cmath>

namespace force_native {
namespace {
Pose transform(const YAML::Node & data) {
  auto flat = vector<16>(data);
  Pose t;
  t.matrix() = Eigen::Map<const Eigen::Matrix<double,4,4,Eigen::RowMajor>>(flat.data());
  require(t.linear().isUnitary(1e-9) && std::abs(t.linear().determinant()-1)<1e-9 &&
          t.matrix().row(3).isApprox(Eigen::RowVector4d(0,0,0,1)), "INVALID_TRANSFORM");
  return t;
}

double positive(const YAML::Node & cfg, const char * key) {
  const auto x = cfg[key].as<double>();
  require(std::isfinite(x) && x > 0, key);
  return x;
}
}  // namespace

Model::Model(const YAML::Node & cfg) {
  for (int j=0; j<7; ++j) {
    origins[j] = transform(cfg["origins"][j]);
    axes[j] = vector<3>(cfg["axes"][j]);
    require(std::abs(axes[j].norm()-1) < 1e-9, "INVALID_AXIS");
  }
  tcp_end = transform(cfg["tcp"]);
  sensor_end = transform(cfg["sensor"]);
  cup_offset = transform(cfg["cup"]);
  gravity_base = vector<3>(cfg["gravity_base"]);
  first = vector<3>(cfg["first"]);
  bias = vector<6>(cfg["bias"]);
  units = vector<6>(cfg["units"]);
  lower = vector<7>(cfg["lower"]);
  upper = vector<7>(cfg["upper"]);
  speed = vector<7>(cfg["speed"]);
  direction = vector<3>(cfg["direction"]);
  mass = positive(cfg,"mass");
  horizon = positive(cfg,"horizon");
  age = positive(cfg,"age");
  sigma = positive(cfg,"sigma");
  damping = positive(cfg,"damping");
  force_limit = positive(cfg,"force_limit");
  torque_limit = positive(cfg,"torque_limit");
  axial_sign = cfg["axial_sign"].as<double>();
  require((units.array()>0).all() && (lower.array()<upper.array()).all() &&
          (speed.array()>0).all() && std::abs(axial_sign)==1 &&
          std::abs(direction.norm()-1)<1e-6, "INVALID_MODEL_LIMITS");
  direction.normalize();
  for (auto row: cfg["anchors"]) anchors.push_back(vector<17>(row));
  for (auto row: cfg["joint_anchors"]) joint_anchors.push_back(vector<7>(row));
  require(anchors.size()>=2 && anchors.size()==joint_anchors.size(), "COVERAGE_DIMENSIONS");
  radius = positive(cfg,"radius");
  joint_radius = positive(cfg,"joint_radius");
}

Pose Model::fk(const V7 & q, J67 & jac, Pose * flange) const {
  Pose p = Pose::Identity();
  for (int i=0; i<7; ++i) {
    p = p * origins[i];
    jac.col(i).head<3>() = p.translation();
    jac.col(i).tail<3>() = p.linear()*axes[i];
    p.rotate(Eigen::AngleAxisd(q[i], axes[i]));
  }
  if (flange) *flange = p;
  p = p * tcp_end;
  for (int i=0; i<7; ++i)
    jac.col(i).head<3>() = jac.col(i).tail<3>().cross(p.translation()-jac.col(i).head<3>());
  return p;
}

Frame Model::evaluate(const Sample & s) const {
  require(s.q.allFinite() && s.raw.allFinite(), "NONFINITE_INPUT");
  Frame f;
  f.stamp=s.stamp; f.counter=s.counter; f.q=s.q;
  Pose flange;
  f.tcp = fk(s.q, f.jac, &flange);
  f.sensor = flange * sensor_end;
  f.cup_pose = f.sensor * cup_offset;
  f.gravity = f.sensor.linear().transpose()*gravity_base;
  f.load << mass*f.gravity, first.cross(f.gravity);
  f.load += bias;
  f.raw = s.raw.cwiseQuotient(units);
  f.net = f.raw-f.load;
  f.cup << cup_offset.linear().transpose()*f.net.head<3>(),
           cup_offset.linear().transpose()*(f.net.tail<3>()-cup_offset.translation().cross(f.net.head<3>()));
  require(f.net.allFinite() && f.cup.allFinite(), "NONFINITE_COMPENSATION");
  return f;
}

bool Model::covered(const Frame & f) const {
  Eigen::Matrix<double,17,1> x;
  x << f.gravity/9.80665, f.q.array().sin().matrix(), f.q.array().cos().matrix();
  bool near = false, same_winding = false;
  for (size_t i=0; i<anchors.size(); ++i) {
    near |= (x-anchors[i]).norm() <= radius;
    same_winding |= (f.q-joint_anchors[i]).cwiseAbs().maxCoeff() <= joint_radius;
    if (near && same_winding) return true;
  }
  return false;
}

Projection Model::project(const Frame & f, double linear, const V3 & angular, double tension) const {
  require((f.q.array()>=lower.array()).all() && (f.q.array()<=upper.array()).all(), "JOINT_LIMIT");
  V3 guarded = f.cup.head<3>();
  const double compression = axial_sign * guarded.z();
  if (compression < 0 && tension >= 0) {
    require(tension>0 && std::isfinite(tension) && -compression<=tension, "VALVE_TENSION_LIMIT");
    guarded.z() = 0.;
  }
  require(guarded.norm() <= force_limit && f.cup.tail<3>().norm() <= torque_limit, "WRENCH_LIMIT");
  Projection out;
  const V3 omega = f.cup_pose.linear()*angular;
  out.requested << direction*linear - omega.cross(f.cup_pose.translation()-f.tcp.translation()), omega;
  require(out.requested.allFinite() && f.jac.allFinite(), "NONFINITE_TWIST");
  const auto & j = f.jac;
  Eigen::JacobiSVD<J67> svd(j);
  require(svd.singularValues().minCoeff() >= sigma, "SINGULARITY");
  Eigen::Matrix<double,6,6> normal = j*j.transpose();
  normal.diagonal().array() += damping*damping;
  Eigen::LDLT<Eigen::Matrix<double,6,6>> solver(normal);
  require(solver.info()==Eigen::Success && solver.isPositive(), "DLS_FAILED");
  out.dq = j.transpose()*solver.solve(out.requested);
  require(out.dq.allFinite(), "INVALID_DQ");
  out.dq /= std::max(1., out.dq.cwiseAbs().cwiseQuotient(speed).maxCoeff());
  double scale = 1.;
  for (int i=0; i<7; ++i) {
    const double travel = out.dq[i]*horizon;
    if (travel!=0) scale = std::min(scale, ((travel>0 ? upper[i] : lower[i])-f.q[i])/travel);
  }
  out.dq *= scale;
  out.q1 = f.q + out.dq*horizon;
  require((out.q1.array()>=lower.array()).all() && (out.q1.array()<=upper.array()).all(), "TARGET_LIMIT");
  J67 next;
  out.tcp1 = fk(out.q1,next);
  out.achieved = next*out.dq;
  out.limited = (out.achieved-out.requested).cwiseAbs().maxCoeff()>1e-6;
  const V3 force = f.sensor.linear()*f.net.head<3>();
  out.tcp_wrench << force, f.sensor.linear()*f.net.tail<3>() -
      (f.tcp.translation()-f.sensor.translation()).cross(force);
  const Eigen::Matrix3d delta = out.tcp1.linear()*f.tcp.linear().transpose();
  out.delta_rpy << std::atan2(delta(2,1),delta(2,2)),
    std::atan2(-delta(2,0),std::hypot(delta(0,0),delta(1,0))), std::atan2(delta(1,0),delta(0,0));
  require(out.achieved.allFinite() && out.delta_rpy.allFinite() && out.tcp_wrench.allFinite(), "NONFINITE_OUTPUT");
  return out;
}
}  // namespace force_native
