#pragma once
#include <Eigen/Geometry>
#include <yaml-cpp/yaml.h>
#include <array>
#include <cstdint>
#include <stdexcept>
#include <string>
#include <vector>

namespace force_native {
using V3 = Eigen::Vector3d;
using V6 = Eigen::Matrix<double, 6, 1>;
using V7 = Eigen::Matrix<double, 7, 1>;
using J67 = Eigen::Matrix<double, 6, 7>;
using Pose = Eigen::Isometry3d;

inline void require(bool ok, const char * reason) {
  if (!ok) throw std::runtime_error(reason);
}

template<int N> Eigen::Matrix<double, N, 1> vector(const YAML::Node & data) {
  require(data.IsSequence() && data.size() == N, "BAD_VECTOR_SIZE");
  Eigen::Matrix<double, N, 1> out;
  for (int i = 0; i < N; ++i) out[i] = data[i].as<double>();
  require(out.allFinite(), "NONFINITE_VECTOR");
  return out;
}

struct Sample {
  int64_t stamp{};
  uint32_t counter{};
  V7 q;
  V6 raw;
};
struct Frame {
  int64_t stamp{};
  uint32_t counter{};
  V7 q;
  V6 raw, load, net, cup;
  V3 gravity;
  Pose sensor, tcp, cup_pose;
  J67 jac;
};
struct Projection {
  V7 q1, dq;
  Pose tcp1;
  V6 requested, achieved, tcp_wrench;
  V3 delta_rpy;
  bool limited;
};

class Model {
 public:
  explicit Model(const YAML::Node & cfg);
  double mass_kg() const { return mass; }
  Frame evaluate(const Sample & s) const;
  bool covered(const Frame & f) const;
  Projection project(const Frame & f, double linear, const V3 & angular, double tension) const;
  V3 direction;
  double horizon, age;
 private:
  Pose fk(const V7 & q, J67 & jac, Pose * flange = nullptr) const;
  std::array<Pose, 7> origins;
  std::array<V3, 7> axes;
  Pose tcp_end, sensor_end, cup_offset;
  V3 gravity_base, first;
  V7 lower, upper, speed;
  V6 bias, units;
  double mass, sigma, damping, force_limit, torque_limit, axial_sign, radius, joint_radius;
  std::vector<Eigen::Matrix<double, 17, 1>> anchors;
  std::vector<V7> joint_anchors;
};
}  // namespace force_native
