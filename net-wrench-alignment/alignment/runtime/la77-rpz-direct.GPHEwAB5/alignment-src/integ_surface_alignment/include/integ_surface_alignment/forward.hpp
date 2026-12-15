#ifndef INTEG_SURFACE_ALIGNMENT__FORWARD_HPP_
#define INTEG_SURFACE_ALIGNMENT__FORWARD_HPP_

#include <array>
#include <optional>
#include <string>

namespace integ_surface_alignment
{

enum class SurfaceMode { HORIZONTAL_SIDE, TOP_SUCTION };

struct ForwardParams
{
  bool enabled{false};
  bool stop_on_stable_force{false};
  bool cumulative_from_feedback{false};
  bool continuous_search{false};
  bool hold_on_search_limit{false};  // Dual execution reserves stopping distance before the limit.
  bool expect_no_box{false};
  bool pending_compensation{false};
  bool rotation_feedforward{false};
  bool estimate_top_stiffness{false};
  double top_search_speed_mps{0.01};
  double top_candidate_gain_m_per_n_s{0.001};
  double top_stiffness_cap_n_per_m{20000.0};
  double delay_estimate_s{0.25};
  double stiffness_n_per_m{600.0};
  double follow_ratio{0.75};
  double rotation_feedforward_gain{1.0};
  double approach_offset_limit_m{0.0};
  // Older profiles selected top suction by enabling stiffness estimation.
  std::optional<SurfaceMode> surface_mode;
  bool top_suction() const noexcept
  {
    return surface_mode ? *surface_mode == SurfaceMode::TOP_SUCTION : estimate_top_stiffness;
  }
  // Reference-frame approach axis and physical up.
  std::array<double, 3> axis_reference{};
  std::array<double, 3> up_reference{};
  double force_sign{0.0};  // Exactly +1 or -1; positive projected force means compression.
  double target_force_n{0.0};
  double force_deadband_n{0.0};
  double aligned_force_error_n{0.0};  // Completion band, at least the control deadband.
  double force_limit_n{0.0};
  double gain_m_per_n_s{0.0};  // Finite, nonzero, with an explicitly commissioned sign.
  double max_speed_mps{0.0};
  double max_acceleration_mps2{0.0};
  double max_step_m{0.0};
  double max_cumulative_m{0.0};
  double max_offset_m{0.0};
  double aligned_speed_mps{0.0};
};

// Disabled configuration ignores forward-only fields. No physical defaults are supplied.
std::string validate_forward_params(const ForwardParams & params);

// Returns force_sign * axis_reference dot (R_reference_cup * F_cup), in N.
// This performs geometry only; the caller applies force protection and the control policy.
// Disabled or invalid configuration, invalid quaternion, or nonfinite data throws invalid_argument.
double project_forward_force(
  const ForwardParams & params, const std::array<double, 4> & q_reference_cup,
  const std::array<double, 6> & wrench_cup);

struct TargetPreview
{
  std::array<double, 3> delta_translation{};  // Reference-frame displacement, m.
  std::array<double, 3> position{};  // Absolute target position in the same reference frame, m.
  std::array<double, 4> orientation_xyzw{};  // Absolute unit target quaternion.
};

// Position = actual + axis_reference * delta_forward_m.
// Orientation = R_actual * Ry(delta_pitch) * Rx(delta_roll); local delta_yaw must be zero.
// Invalid data/configuration, step excess, or a nonzero disabled displacement throws invalid_argument.
// A preview is a single sample's target, not an execution acknowledgement or a trajectory.
TargetPreview compose_target_preview(
  const ForwardParams & params, const std::array<double, 3> & actual_position,
  const std::array<double, 4> & actual_orientation, const std::array<double, 3> & delta_rpy,
  double delta_forward_m);

}  // namespace integ_surface_alignment

#endif  // INTEG_SURFACE_ALIGNMENT__FORWARD_HPP_
