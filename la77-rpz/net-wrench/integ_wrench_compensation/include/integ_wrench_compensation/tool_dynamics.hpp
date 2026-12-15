#pragma once

#include <array>
#include <cstdint>
#include <string>
#include <vector>
#include <Eigen/Core>
#include "integ_wrench_compensation/detail/resources.hpp"

namespace integ_wrench_compensation
{
// One rigid tool, expressed about its COM in sensor axes. Selected URDF links
// must be fixed relative to the sensor; a sensor frame need not be their parent.
struct RigidTool
{
  double mass{};
  Eigen::Vector3d com{Eigen::Vector3d::Zero()};
  Eigen::Matrix3d inertia{Eigen::Matrix3d::Zero()};
};

struct ToolMotionSample
{
  std::int64_t stamp_ns{};
  std::uint64_t counter{}, generation{};
  std::vector<double> position, velocity, acceleration;
};

struct ToolMotionResult
{
  std::array<double, 6> inertia{};  // m*a, I*alpha + omega x I*omega + r x m*a
  std::array<double, 6> gravity{};
  bool stationary{};
};

class ToolDynamics
{
public:
  // Strict, explicit configuration. Construction parses URDF once; update has
  // fixed-size working storage, bounded loops and no file/network operations.
  ToolDynamics(const std::string & urdf, const std::string & configuration,
    const std::string & sensor_frame, double calibrated_mass,
    const detail::Vector3 & calibrated_com);
  bool update(const ToolMotionSample & sample, ToolMotionResult & result, std::string & reason);
  void reset();
  const RigidTool & tool() const {return tool_;}
  const std::vector<std::string> & joint_names() const {return names_;}
  bool feedback_acceleration() const {return feedback_acceleration_;}
  const std::string & id() const {return id_;}

private:
  struct Step
  {
    Eigen::Vector3d translation, axis;
    Eigen::Matrix3d rotation;
    int index{-1};
    bool prismatic{};
  };
  using State = std::array<double, 64>;
  RigidTool tool_;
  std::vector<Step> steps_;
  std::vector<std::string> names_;
  std::string id_;
  Eigen::Vector3d gravity_;
  State speed_limit_{}, acceleration_limit_{}, stationary_speed_{}, stationary_acceleration_{};
  State previous_velocity_{}, older_velocity_{};
  std::int64_t last_stamp_{}, older_stamp_{};
  std::uint64_t last_counter_{}, generation_{};
  double min_dt_{}, max_dt_{}, max_com_acceleration_{}, max_omega_{}, max_alpha_{};
  bool feedback_acceleration_{};
};
}  // namespace integ_wrench_compensation
