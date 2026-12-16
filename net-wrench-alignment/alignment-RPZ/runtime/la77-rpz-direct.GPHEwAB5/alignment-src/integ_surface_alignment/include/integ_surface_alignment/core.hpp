#ifndef INTEG_SURFACE_ALIGNMENT__CORE_HPP_
#define INTEG_SURFACE_ALIGNMENT__CORE_HPP_

#include <array>
#include <limits>
#include <deque>
#include <utility>
#include <optional>
#include <string>

#include "integ_surface_alignment/forward.hpp"
#include "integ_surface_alignment/stability.hpp"

namespace integ_surface_alignment
{

enum class Phase { IDLE, WAIT_CONTACT, WAIT_SETTLED, ALIGNING, ALIGNED_CANDIDATE, FAULT };
const char * phase_name(Phase phase) noexcept;

// All physical values must be supplied explicitly. Zero-initialized Params are invalid.
// Wrench is compensated once upstream and expressed at the cup centre in the current cup axes.
struct Params
{
  double gain_roll{0.0};  // Signed rad/(s N m); each sign requires commissioning.
  double gain_pitch{0.0};
  double moment_deadband_roll{0.0};
  double moment_deadband_pitch{0.0};
  double axial_force_sign{0.0};  // Exactly +1 or -1; compression = sign * Fz.
  double contact_force_on{0.0};
  double contact_force_off{0.0};
  double axial_force_min{0.0};  // Completion requires compression in [min, max].
  double axial_force_max{0.0};
  double axial_force_limit{0.0};  // Absolute axial force, including tension, aborts above this.
  double lateral_force_max{0.0};
  double moment_norm_max{0.0};
  double aligned_moment_roll{0.0};
  double aligned_moment_pitch{0.0};
  double aligned_angular_speed{0.0};
  double stable_duration_s{0.0};
  double seat_average_window_s{0.0};
  double seat_peak_to_peak_n{0.0};
  unsigned int seat_required_windows{1};
  std::optional<double> seat_hold_min_n, seat_hold_max_n;
  double contact_loss_timeout_s{0.0};
  double operation_timeout_s{0.0};
  double max_dt_s{0.0};
  double step_budget_dt_s{0.0};  // Optional reserve for late ticks; zero preserves existing profiles.
  double wrench_lowpass_hz{0.0};
  double max_angular_speed{0.0};
  double max_angular_acceleration{0.0};
  double max_step_angle{0.0};
  double max_cumulative_angle{0.0};
  ForwardParams forward;
};

std::string validate_params(const Params & params);
// Returns the fault reason, or an empty string for a finite wrench within protection limits.
std::string validate_wrench(const Params & params, const std::array<double, 6> & wrench,
  double tension_limit_n = 0.0);
bool forward_overload(const Params & params, double force, double tension_limit_n);

struct Input
{
  std::array<double, 6> wrench{};  // Fx, Fy, Fz [N], Mx, My, Mz [N m].
  std::array<double, 4> orientation_xyzw{};  // Current cup orientation in one fixed frame.
  double now{0.0};  // Monotonic session time, in seconds.
  double dt{0.0};   // Actual interval since the previous accepted input.
  std::array<double, 3> position_reference{};  // Actual cup centre, metres.
  double forward_force_n{0.0};  // Signed compression projected onto the robot heading axis.
  bool session_tared{false};
};

struct Result
{
  Phase phase{Phase::IDLE};
  std::string reason;
  std::array<double, 3> delta_rpy{};  // Current cup axes, radians; local yaw is always zero.
  std::array<double, 3> angular_velocity{};
  double cumulative_angle{0.0};  // Sum of emitted correction magnitudes; never refunded.
  bool emit{false};
  double delta_forward_m{0.0};  // Robot heading displacement, not cup-local Z or delta_rpy.z.
  double forward_velocity_mps{0.0};
  bool valve_hold{false};
  bool valve_pressure_recovered{false};
  double valve_hold_s{0.0};
  double valve_min_axial_n{std::numeric_limits<double>::infinity()};
  double forward_pending_m{0.0};
  double forward_force_pred_n{0.0};
  double cumulative_forward_m{0.0};  // Measured or suggested axial path length, as configured.
  double forward_force_n{0.0};  // Filtered compression along the configured robot heading.
  std::optional<double> seat_mean_force_n, seat_peak_to_peak_n, contact_stiffness_n_per_m;
  unsigned int seat_valid_windows{0};
  double forward_gain_m_per_n_s{0.0};
  double forward_error_n{0.0};  // Target minus filtered compression.
};

class Core
{
public:
  explicit Core(Params params);  // Throws invalid_argument if configuration is incomplete.
  bool start(double now, const std::array<double, 4> & orientation_xyzw,
    const std::array<double, 3> & position_reference);
  bool confirm_stopped(double now,
    std::optional<std::array<double, 3>> stopped_position = std::nullopt);
  bool notify_valve(double tension_limit_n, double available_forward_m,
    std::optional<std::array<double, 3>> position = std::nullopt);
  bool confirm_suction_hold();
  bool monitor_return();
  void stop();
  void reset();
  void fail(const std::string & reason);
  Result step(const Input & input);
  const Result & result() const noexcept;

private:
  Params params_;
  Result result_;
  std::array<double, 4> start_orientation_{};
  std::array<double, 3> start_position_reference_{};
  std::array<double, 6> filtered_{};
  std::array<double, 3> velocity_{};
  double started_at_{0.0};
  double last_input_at_{0.0};
  double stable_since_{0.0};
  double contact_lost_at_{0.0};
  double filtered_forward_{0.0};
  double forward_velocity_{0.0};
  double previous_forward_offset_{0.0};
  unsigned int contact_cycles_{0};
  bool contact_budget_started_{false};
  bool search_limit_held_{false};
  bool suction_held_{false};
  bool returning_{false};
  double approach_at_contact_{0.0};
  double return_travel_{0.0};
  double valve_hold_started_{0.0};
  double tension_limit_n_{0.0};
  double valve_forward_budget_m_{0.0};
  double valve_max_forward_m_{0.0};
  std::optional<std::array<double, 3>> valve_position_;
  bool filter_ready_{false};
  bool contact_{false};
  bool contact_loss_pending_{false};
  bool stable_pending_{false};
  Samples<1> seat_samples_;
  std::optional<double> offset_at_4n_, previous_compression_, previous_search_offset_;
  double effective_gain_{0.0};
  std::deque<std::pair<double, double>> pending_forward_;
};

}  // namespace integ_surface_alignment

#endif  // INTEG_SURFACE_ALIGNMENT__CORE_HPP_
