#include "integ_surface_alignment/forward.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <utility>

namespace integ_surface_alignment
{
namespace
{

// Numerical acceptance tolerance, not a physical alignment or motion threshold.
constexpr double unit_tolerance = 1e-6;

template<std::size_t N>
bool finite(const std::array<double, N> & values)
{
  return std::all_of(values.begin(), values.end(), [](double value) { return std::isfinite(value); });
}

double vector_norm(const std::array<double, 3> & value)
{
  return std::hypot(value[0], value[1], value[2]);
}

std::array<double, 4> unit_quaternion(const std::array<double, 4> & value)
{
  const double norm = std::hypot(std::hypot(value[0], value[1]), std::hypot(value[2], value[3]));
  if (!finite(value) || !std::isfinite(norm) || std::abs(norm - 1.0) > unit_tolerance) {
    throw std::invalid_argument("expected a finite unit quaternion");
  }
  return {value[0] / norm, value[1] / norm, value[2] / norm, value[3] / norm};
}

std::array<double, 4> multiply(
  const std::array<double, 4> & a, const std::array<double, 4> & b)
{
  return {
    a[3] * b[0] + a[0] * b[3] + a[1] * b[2] - a[2] * b[1],
    a[3] * b[1] - a[0] * b[2] + a[1] * b[3] + a[2] * b[0],
    a[3] * b[2] + a[0] * b[1] - a[1] * b[0] + a[2] * b[3],
    a[3] * b[3] - a[0] * b[0] - a[1] * b[1] - a[2] * b[2]};
}

void require_configuration(const ForwardParams & params)
{
  const auto error = validate_forward_params(params);
  if (!error.empty()) {
    throw std::invalid_argument(error);
  }
}

}  // namespace

std::string validate_forward_params(const ForwardParams & params)
{
  if (!params.enabled) {
    return {};
  }
  const double axis_norm = vector_norm(params.axis_reference);
  const double up_norm = vector_norm(params.up_reference);
  if (!finite(params.axis_reference) || !finite(params.up_reference) ||
    !std::isfinite(axis_norm) || !std::isfinite(up_norm) ||
    std::abs(axis_norm - 1.0) > unit_tolerance || std::abs(up_norm - 1.0) > unit_tolerance)
  {
    return "forward axis and up must be finite unit vectors";
  }
  double dot = 0.0;
  for (std::size_t i = 0; i < params.axis_reference.size(); ++i) {
    dot += (params.axis_reference[i] / axis_norm) * (params.up_reference[i] / up_norm);
  }
  if (params.estimate_top_stiffness && !params.top_suction()) {
    return "top stiffness estimation requires top_suction";
  }
  if (params.top_suction()) {
    const auto positive = [](double value) { return std::isfinite(value) && value > 0.0; };
    if (dot > -std::cos(15.0 * std::acos(-1.0) / 180.0) ||
        !positive(params.top_search_speed_mps) || !positive(params.top_candidate_gain_m_per_n_s) ||
        !positive(params.top_stiffness_cap_n_per_m)) {
      return "top suction needs a downward axis and positive candidate limits";
    }
  } else if (std::abs(dot) > unit_tolerance) {
    return "forward axis must be perpendicular to up in the reference frame";
  }
  if (params.force_sign != 1.0 && params.force_sign != -1.0) {
    return "forward force_sign must be +1 or -1";
  }
  if (!std::isfinite(params.gain_m_per_n_s) || params.gain_m_per_n_s == 0.0) {
    return "forward gain must be finite, nonzero and have a commissioned sign";
  }
  const std::pair<const char *, double> positive_values[] = {
    {"target_force_n", params.target_force_n},
    {"force_deadband_n", params.force_deadband_n},
    {"aligned_force_error_n", params.aligned_force_error_n},
    {"force_limit_n", params.force_limit_n},
    {"max_speed_mps", params.max_speed_mps},
    {"max_acceleration_mps2", params.max_acceleration_mps2},
    {"max_step_m", params.max_step_m},
    {"max_cumulative_m", params.max_cumulative_m},
    {"delay_estimate_s", params.delay_estimate_s},
    {"stiffness_n_per_m", params.stiffness_n_per_m},
    {"follow_ratio", params.follow_ratio},
    {"rotation_feedforward_gain", params.rotation_feedforward_gain},
    {"max_offset_m", params.max_offset_m},
    {"aligned_speed_mps", params.aligned_speed_mps}};
  for (const auto & entry : positive_values) {
    if (!std::isfinite(entry.second) || entry.second <= 0.0) {
      return std::string("forward ") + entry.first + " must be finite and positive";
    }
  }
  // Subtract the target so finite but overflowing tolerance sums cannot pass.
  if (params.target_force_n > params.force_limit_n ||
    params.force_deadband_n > params.target_force_n ||
    params.aligned_force_error_n < params.force_deadband_n ||
    params.aligned_force_error_n > params.target_force_n ||
    params.aligned_force_error_n > params.force_limit_n - params.target_force_n)
  {
    return "forward completion band must include the deadband and fit within zero and force_limit_n";
  }
  if (params.max_step_m > params.max_offset_m || params.max_offset_m > params.max_cumulative_m ||
    params.aligned_speed_mps > params.max_speed_mps)
  {
    return "forward step, offset, cumulative distance or speed bounds are inconsistent";
  }
  return {};
}

double project_forward_force(
  const ForwardParams & params, const std::array<double, 4> & q_reference_cup,
  const std::array<double, 6> & wrench_cup)
{
  require_configuration(params);
  if (!params.enabled) {
    throw std::invalid_argument("forward force projection requires enabled configuration");
  }
  if (!finite(wrench_cup)) {
    throw std::invalid_argument("forward projection requires a finite wrench");
  }
  const auto q = unit_quaternion(q_reference_cup);
  const double x = q[0], y = q[1], z = q[2], w = q[3];
  const double fx = wrench_cup[0], fy = wrench_cup[1], fz = wrench_cup[2];
  const std::array<double, 3> force_reference{
    (1.0 - 2.0 * (y * y + z * z)) * fx + 2.0 * (x * y - z * w) * fy + 2.0 * (x * z + y * w) * fz,
    2.0 * (x * y + z * w) * fx + (1.0 - 2.0 * (x * x + z * z)) * fy + 2.0 * (y * z - x * w) * fz,
    2.0 * (x * z - y * w) * fx + 2.0 * (y * z + x * w) * fy + (1.0 - 2.0 * (x * x + y * y)) * fz};
  double projection = 0.0;
  const double axis_norm = vector_norm(params.axis_reference);
  for (std::size_t i = 0; i < force_reference.size(); ++i) {
    projection += params.axis_reference[i] / axis_norm * force_reference[i];
  }
  projection *= params.force_sign;
  if (!finite(force_reference) || !std::isfinite(projection)) {
    throw std::invalid_argument("forward force projection is nonfinite");
  }
  return projection;
}

TargetPreview compose_target_preview(
  const ForwardParams & params, const std::array<double, 3> & actual_position,
  const std::array<double, 4> & actual_orientation, const std::array<double, 3> & delta_rpy,
  double delta_forward_m)
{
  require_configuration(params);
  if (!finite(actual_position) || !finite(delta_rpy) || !std::isfinite(delta_forward_m)) {
    throw std::invalid_argument("target composition requires finite position and increments");
  }
  if (delta_rpy[2] != 0.0) {
    throw std::invalid_argument("target composition requires zero local delta yaw");
  }
  if ((!params.enabled && delta_forward_m != 0.0) ||
    (params.enabled && std::abs(delta_forward_m) > params.max_step_m))
  {
    throw std::invalid_argument("forward displacement is disabled or exceeds max_step_m");
  }
  const auto current = unit_quaternion(actual_orientation);
  const std::array<double, 4> pitch{0.0, std::sin(delta_rpy[1] * 0.5), 0.0, std::cos(delta_rpy[1] * 0.5)};
  const std::array<double, 4> roll{std::sin(delta_rpy[0] * 0.5), 0.0, 0.0, std::cos(delta_rpy[0] * 0.5)};
  TargetPreview result;
  result.orientation_xyzw = unit_quaternion(multiply(multiply(current, pitch), roll));
  if (params.enabled) {
    const double axis_norm = vector_norm(params.axis_reference);
    for (std::size_t i = 0; i < result.delta_translation.size(); ++i) {
      result.delta_translation[i] = params.axis_reference[i] / axis_norm * delta_forward_m;
    }
  }
  for (std::size_t i = 0; i < result.position.size(); ++i) {
    result.position[i] = actual_position[i] + result.delta_translation[i];
  }
  if (!finite(result.delta_translation) || !finite(result.position)) {
    throw std::invalid_argument("target composition produced a nonfinite position");
  }
  return result;
}

}  // namespace integ_surface_alignment
