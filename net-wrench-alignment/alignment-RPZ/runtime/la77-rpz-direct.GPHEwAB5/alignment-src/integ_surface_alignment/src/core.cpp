#include "integ_surface_alignment/core.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <utility>

#include <Eigen/Geometry>

namespace integ_surface_alignment
{
namespace
{

bool positive(double value) { return std::isfinite(value) && value > 0.0; }

bool quaternion(const std::array<double, 4> & input, Eigen::Quaterniond & value)
{
  if (!std::all_of(input.begin(), input.end(), [](double v) { return std::isfinite(v); })) {
    return false;
  }
  value = Eigen::Quaterniond(input[3], input[0], input[1], input[2]);
  if (std::abs(value.norm() - 1.0) > 1e-6) {
    return false;
  }
  value.normalize();
  return true;
}

double deadzone(double value, double width)
{
  return std::copysign(std::max(0.0, std::abs(value) - width), value);
}

void clear_output(Result & result)
{
  result.emit = false;
  result.delta_rpy.fill(0.0);
  result.angular_velocity.fill(0.0);
  result.delta_forward_m = 0.0;
  result.forward_velocity_mps = 0.0;
}

}  // namespace

const char * phase_name(Phase phase) noexcept
{
  switch (phase) {
    case Phase::IDLE: return "IDLE";
    case Phase::WAIT_CONTACT: return "WAIT_CONTACT";
    case Phase::WAIT_SETTLED: return "WAIT_SETTLED";
    case Phase::ALIGNING: return "ALIGNING";
    case Phase::ALIGNED_CANDIDATE: return "ALIGNED_CANDIDATE";
    case Phase::FAULT: return "FAULT";
  }
  return "UNKNOWN";
}

std::string validate_params(const Params & p)
{
  if (!std::isfinite(p.seat_average_window_s) || p.seat_average_window_s < 0.0 ||
      p.seat_average_window_s >= p.operation_timeout_s ||
      (p.seat_average_window_s > 0.0 && !(p.forward.enabled && p.forward.stop_on_stable_force))) {
    return "seat average window requires force-only completion and a valid duration";
  }
  const auto forward_error = validate_forward_params(p.forward);
  if (!std::isfinite(p.step_budget_dt_s) || p.step_budget_dt_s < 0.0 || p.step_budget_dt_s > p.max_dt_s) {
    return "step_budget_dt_s must be in [0, max_dt_s]";
  }
  if (!forward_error.empty()) { return forward_error; }
  if (p.seat_required_windows < 1 || p.seat_required_windows > 10 ||
      !std::isfinite(p.seat_peak_to_peak_n) || p.seat_peak_to_peak_n < 0.0 ||
      p.seat_required_windows * p.seat_average_window_s >= p.operation_timeout_s ||
      (p.seat_required_windows > 1 && p.seat_average_window_s <= 0.0)) {
    return "invalid seat stability window";
  }
  if (!std::isfinite(p.gain_roll) || p.gain_roll == 0.0 ||
      !std::isfinite(p.gain_pitch) || p.gain_pitch == 0.0) {
    return "gains must be finite, nonzero and have commissioned signs";
  }
  if (p.axial_force_sign != 1.0 && p.axial_force_sign != -1.0) {
    return "axial_force_sign must be +1 or -1";
  }
  if (!std::isfinite(p.wrench_lowpass_hz) || p.wrench_lowpass_hz < 0.0) {
    return "wrench_lowpass_hz must be finite and nonnegative";
  }
  const std::pair<const char *, double> positive_values[] = {
    {"moment_deadband_roll", p.moment_deadband_roll},
    {"moment_deadband_pitch", p.moment_deadband_pitch},
    {"contact_force_on", p.contact_force_on}, {"contact_force_off", p.contact_force_off},
    {"axial_force_min", p.axial_force_min}, {"axial_force_max", p.axial_force_max},
    {"axial_force_limit", p.axial_force_limit},
    {"lateral_force_max", p.lateral_force_max}, {"moment_norm_max", p.moment_norm_max},
    {"aligned_moment_roll", p.aligned_moment_roll},
    {"aligned_moment_pitch", p.aligned_moment_pitch},
    {"aligned_angular_speed", p.aligned_angular_speed},
    {"stable_duration_s", p.stable_duration_s},
    {"contact_loss_timeout_s", p.contact_loss_timeout_s},
    {"operation_timeout_s", p.operation_timeout_s}, {"max_dt_s", p.max_dt_s},
    {"max_angular_speed", p.max_angular_speed},
    {"max_angular_acceleration", p.max_angular_acceleration},
    {"max_step_angle", p.max_step_angle}, {"max_cumulative_angle", p.max_cumulative_angle}};
  for (const auto & entry : positive_values) {
    if (!positive(entry.second)) {
      return std::string(entry.first) + " must be finite and positive";
    }
  }
  if (!(p.contact_force_off < p.contact_force_on &&
        p.contact_force_off <= p.axial_force_min && p.axial_force_min < p.axial_force_max &&
        p.contact_force_on <= p.axial_force_max && p.axial_force_max <= p.axial_force_limit)) {
    return "contact and axial force bounds are inconsistent";
  }
  if (p.seat_hold_min_n || p.seat_hold_max_n) {
    if (!p.seat_hold_min_n || !p.seat_hold_max_n || p.seat_average_window_s <= 0.0 ||
      !std::isfinite(*p.seat_hold_min_n) || !std::isfinite(*p.seat_hold_max_n) ||
      *p.seat_hold_min_n <= p.contact_force_off || *p.seat_hold_min_n > p.axial_force_min ||
      *p.seat_hold_max_n < p.axial_force_max || *p.seat_hold_max_n >= p.axial_force_limit) {
      return "seat hold window must enclose entry and be strictly inside contact and protection limits";
    }
  }
  if (p.forward.hold_on_search_limit && !(p.forward.enabled && p.forward.continuous_search)) {
    return "search-limit hold requires continuous forward search";
  }
  if (p.forward.expect_no_box && !p.forward.hold_on_search_limit) {
    return "no-box mode requires search-limit hold";
  }
  if (p.aligned_moment_roll < p.moment_deadband_roll ||
      p.aligned_moment_pitch < p.moment_deadband_pitch ||
      std::hypot(p.aligned_moment_roll, p.aligned_moment_pitch) > p.moment_norm_max ||
      p.aligned_angular_speed > p.max_angular_speed) {
    return "alignment thresholds exceed limits or exclude the deadband";
  }
  if (p.max_step_angle > p.max_cumulative_angle || p.max_cumulative_angle > std::acos(-1.0) ||
      p.max_dt_s >= p.operation_timeout_s || p.stable_duration_s >= p.operation_timeout_s ||
      p.contact_loss_timeout_s >= p.operation_timeout_s) {
    return "angle or duration bounds are inconsistent";
  }
  return {};
}

Core::Core(Params params) : params_(std::move(params))
{
  const auto error = validate_params(params_);
  if (!error.empty()) {
    throw std::invalid_argument(error);
  }
}

std::string validate_wrench(const Params & p, const std::array<double, 6> & w,
  double tension_limit_n)
{
  if (!std::all_of(w.begin(), w.end(), [](double value) { return std::isfinite(value); })) {
    return "INVALID_INPUT";
  }
  const double compression = p.axial_force_sign * w[2];
  if (compression > p.axial_force_limit ||
    compression < -(tension_limit_n > 0.0 ? tension_limit_n : p.axial_force_limit)) {
    return p.forward.continuous_search && tension_limit_n > 0.0 && compression < -tension_limit_n ?
      "VALVE_TENSION_LIMIT" : "AXIAL_FORCE_LIMIT";
  }
  if (std::hypot(w[0], w[1]) > p.lateral_force_max) {
    return "LATERAL_FORCE_LIMIT";
  }
  if (std::hypot(w[3], w[4], w[5]) > p.moment_norm_max) {
    return "MOMENT_LIMIT";
  }
  return {};
}

bool forward_overload(const Params & p, double force, double tension_limit_n)
{
  return force > p.forward.force_limit_n ||
    force < -(tension_limit_n > 0.0 ? tension_limit_n : p.forward.force_limit_n);
}

bool Core::notify_valve(double tension_limit_n, double available_forward_m,
  std::optional<std::array<double, 3>> position)
{
  const auto phase = result_.phase;
  if ((phase != Phase::WAIT_SETTLED && phase != Phase::ALIGNING &&
    phase != Phase::ALIGNED_CANDIDATE) ||
    !positive(tension_limit_n) || !positive(available_forward_m)) {return false;}
  if (tension_limit_n_ == 0.0) {
    tension_limit_n_ = tension_limit_n;
    valve_forward_budget_m_ = valve_max_forward_m_ = available_forward_m;
    valve_position_ = position;
  }
  return true;
}

bool Core::start(double now, const std::array<double, 4> & orientation_xyzw,
  const std::array<double, 3> & position_reference)
{
  if (result_.phase != Phase::IDLE) {
    return false;
  }
  Eigen::Quaterniond orientation;
  if (!std::isfinite(now) || !quaternion(orientation_xyzw, orientation) ||
    !std::all_of(position_reference.begin(), position_reference.end(), [](double x) { return std::isfinite(x); })) {
    fail("INVALID_START");
    return false;
  }
  reset();
  start_orientation_ = {orientation.x(), orientation.y(), orientation.z(), orientation.w()};
  start_position_reference_ = position_reference;
  started_at_ = now;
  last_input_at_ = now;
  result_.phase = Phase::WAIT_CONTACT;
  result_.reason = "WAIT_CONTACT";
  return true;
}

bool Core::confirm_stopped(double now,
  std::optional<std::array<double, 3>> stopped_position)
{
  if (result_.phase != Phase::WAIT_SETTLED) {
    return false;
  }
  if (!std::isfinite(now) || now < last_input_at_ ||
      now - last_input_at_ > params_.max_dt_s ||
      now - started_at_ > params_.operation_timeout_s) {
    fail("STOP_CONFIRMATION_STALE");
    return false;
  }
  if (!contact_ && tension_limit_n_ == 0.0) {
    return false;
  }
  if (params_.forward.approach_offset_limit_m > 0.0 || params_.forward.cumulative_from_feedback) {
    if (!stopped_position || !std::all_of(stopped_position->begin(), stopped_position->end(),
      [](double value) {return std::isfinite(value);}))
    {
      fail("STOP_POSITION_INVALID");
      return false;
    }
    start_position_reference_ = *stopped_position;
  }
  result_.phase = Phase::ALIGNING;
  result_.reason = "ALIGNING";
  stable_pending_ = false;
  return true;
}

void Core::stop()
{
  if (result_.phase == Phase::FAULT) {
    return;
  }
  reset();
  result_.reason = "STOPPED";
}

void Core::reset()
{
  result_ = Result{};
  seat_samples_.clear();
  offset_at_4n_.reset();
  previous_compression_.reset();
  previous_search_offset_.reset();
  effective_gain_ = params_.forward.top_suction() ?
    std::copysign(std::min(std::abs(params_.forward.gain_m_per_n_s),
    params_.forward.top_candidate_gain_m_per_n_s), params_.forward.gain_m_per_n_s) :
    params_.forward.gain_m_per_n_s;
  result_.forward_gain_m_per_n_s = effective_gain_;
  pending_forward_.clear();
  tension_limit_n_ = valve_forward_budget_m_ = valve_max_forward_m_ = 0.0;
  valve_position_.reset();
  start_orientation_.fill(0.0);
  start_position_reference_.fill(0.0);
  filtered_.fill(0.0);
  velocity_.fill(0.0);
  filtered_forward_ = forward_velocity_ = 0.0;
  previous_forward_offset_ = 0.0;
  contact_cycles_ = 0;
  contact_budget_started_ = false;
  search_limit_held_ = false;
  suction_held_ = false;
  returning_ = false;
  approach_at_contact_ = return_travel_ = 0.0;
  valve_hold_started_ = 0.0;
  started_at_ = last_input_at_ = stable_since_ = contact_lost_at_ = 0.0;
  filter_ready_ = contact_ = contact_loss_pending_ = stable_pending_ = false;
}

void Core::fail(const std::string & reason)
{
  if (result_.phase == Phase::FAULT) {
    return;
  }
  result_.phase = Phase::FAULT;
  result_.reason = reason;
  clear_output(result_);
  velocity_.fill(0.0);
  forward_velocity_ = 0.0;
  stable_pending_ = false;
}

Result Core::step(const Input & input)
{
  clear_output(result_);
  if (result_.phase == Phase::IDLE || result_.phase == Phase::FAULT) {
    return result_;
  }
  if (!std::isfinite(input.now) || !positive(input.dt) || input.dt > params_.max_dt_s ||
      input.now <= last_input_at_ || std::abs(input.now - last_input_at_ - input.dt) > 1e-6) {
    fail("INVALID_DT");
    return result_;
  }
  if (input.now - started_at_ > params_.operation_timeout_s) {
    fail("OPERATION_TIMEOUT");
    return result_;
  }
  Eigen::Quaterniond orientation, initial;
  if (!quaternion(input.orientation_xyzw, orientation)) {
    fail("INVALID_INPUT");
    return result_;
  }
  (void)quaternion(start_orientation_, initial);
  if (initial.angularDistance(orientation) > params_.max_cumulative_angle) {
    fail("ORIENTATION_LIMIT");
    return result_;
  }
  const auto & w = input.wrench;
  // Protection observes raw compensated data; the low-pass must not hide an overload.
  const auto wrench_error = validate_wrench(params_, w, tension_limit_n_);
  if (!wrench_error.empty()) {
    fail(wrench_error);
    return result_;
  }
  bool searching = params_.forward.continuous_search && result_.phase == Phase::WAIT_CONTACT;
  bool search_budget = params_.forward.continuous_search && !contact_budget_started_;
  double forward_offset = 0.0;
  if (params_.forward.enabled) {
    if (!std::isfinite(input.forward_force_n) ||
      !std::all_of(input.position_reference.begin(), input.position_reference.end(),
      [](double v) { return std::isfinite(v); })) {
      fail("INVALID_FORWARD_INPUT"); return result_;
    }
    if (forward_overload(params_, input.forward_force_n, tension_limit_n_)) {
      fail("FORWARD_FORCE_LIMIT"); return result_;
    }
    for (std::size_t i = 0; i < 3; ++i) {
      forward_offset += params_.forward.axis_reference[i] *
        (input.position_reference[i] - start_position_reference_[i]);
    }
    forward_offset /= std::hypot(params_.forward.axis_reference[0],
      params_.forward.axis_reference[1], params_.forward.axis_reference[2]);
    if (returning_) {
      // Keep the contact frame, but count the reverse stroke separately.
      const auto & limits = params_.forward;
      return_travel_ += std::abs(forward_offset - previous_forward_offset_);
      previous_forward_offset_ = forward_offset;
      if (!std::isfinite(forward_offset) || forward_offset > limits.max_offset_m ||
        forward_offset < -std::abs(approach_at_contact_) - limits.max_offset_m ||
        return_travel_ > std::abs(approach_at_contact_) + limits.max_cumulative_m)
      {
        fail("RETURN_TRAVEL_LIMIT");
        return result_;
      }
      last_input_at_ = input.now;
      result_.reason = "RETURN_MONITOR";
      return result_;
    }
    const bool approaching = search_budget || result_.phase == Phase::WAIT_CONTACT ||
      result_.phase == Phase::WAIT_SETTLED;
    const double offset_limit = approaching && params_.forward.approach_offset_limit_m > 0.0 ?
      params_.forward.approach_offset_limit_m : params_.forward.max_offset_m;
    if (!std::isfinite(forward_offset) || std::abs(forward_offset) > offset_limit) {
      const bool expected_search_end = !params_.forward.hold_on_search_limit && (search_budget || searching);
      fail(expected_search_end ? "BOX_NOT_FOUND" : "FORWARD_OFFSET_LIMIT"); return result_;
    }
    if (params_.forward.cumulative_from_feedback && !approaching) {
      // Accumulate actual travel in either direction, including motion during a hold.
      result_.cumulative_forward_m += std::abs(forward_offset - previous_forward_offset_);
      previous_forward_offset_ = forward_offset;
      if (result_.cumulative_forward_m > params_.forward.max_cumulative_m) {
        fail("FORWARD_CUMULATIVE_LIMIT"); return result_;
      }
    }
  }
  last_input_at_ = input.now;
  const bool force_only_stop = params_.forward.enabled && params_.forward.stop_on_stable_force;
  const double axial_compression = params_.axial_force_sign * w[2];
  const bool apply_lowpass = filter_ready_ && params_.wrench_lowpass_hz > 0.0;
  const double alpha = apply_lowpass ?
    -std::expm1(-2.0 * std::acos(-1.0) * params_.wrench_lowpass_hz * input.dt) : 0.0;
  if (params_.forward.enabled) {
    const double pressure = force_only_stop ? axial_compression : input.forward_force_n;
    filtered_forward_ = apply_lowpass ? filtered_forward_ + alpha *
      (pressure - filtered_forward_) : pressure;
    result_.forward_force_n = filtered_forward_;
    result_.forward_error_n = params_.forward.target_force_n - filtered_forward_;
  }
  for (std::size_t i = 0; i < filtered_.size(); ++i) {
    filtered_[i] = apply_lowpass ? filtered_[i] + alpha * (w[i] - filtered_[i]) : w[i];
  }
  filter_ready_ = true;
  const double axial = params_.axial_force_sign * filtered_[2];
  const double contact_sample = input.session_tared && result_.phase == Phase::WAIT_CONTACT ?
    axial_compression : axial;
  if (contact_sample >= params_.contact_force_on ||
    (tension_limit_n_ > 0.0 && result_.phase == Phase::ALIGNING &&
    axial > params_.contact_force_off)) {
    contact_ = true;
  } else if (axial <= params_.contact_force_off) {
    contact_ = false;
  }
  if (searching && params_.forward.estimate_top_stiffness) {
    const auto crossing_offset = [&](double threshold) {
        const double fraction = (threshold - *previous_compression_) /
          (axial_compression - *previous_compression_);
        return *previous_search_offset_ + fraction * (forward_offset - *previous_search_offset_);
      };
    if (axial_compression < 4.0) { offset_at_4n_.reset(); }
    if (previous_compression_ && *previous_compression_ < 4.0 && axial_compression >= 4.0) {
      offset_at_4n_ = crossing_offset(4.0);
    }
    if (offset_at_4n_ && previous_compression_ &&
        *previous_compression_ < 10.0 && axial_compression >= 10.0) {
      const auto & forward = params_.forward;
      const double displacement = crossing_offset(10.0) - *offset_at_4n_;
      const double stiffness = displacement >= 0.0003 ?
        std::min(6.0 / displacement, forward.top_stiffness_cap_n_per_m) :
        forward.top_stiffness_cap_n_per_m;
      result_.contact_stiffness_n_per_m = stiffness;
      effective_gain_ = std::copysign(std::min(std::abs(effective_gain_),
          0.3 / (stiffness * forward.delay_estimate_s)), effective_gain_);
      result_.forward_gain_m_per_n_s = effective_gain_;
    }
    previous_compression_ = axial_compression;
    previous_search_offset_ = forward_offset;
  }
  if (searching) {
    contact_cycles_ = axial >= params_.contact_force_on ? contact_cycles_ + 1 : 0;
    contact_ = contact_cycles_ >= 2;
    if (contact_) {
      if (params_.forward.expect_no_box || search_limit_held_) {
        fail(params_.forward.expect_no_box ? "UNEXPECTED_CONTACT_IN_NO_BOX_TRIAL" :
          "CONTACT_AFTER_SEARCH_HOLD");
        return result_;
      }
      result_.phase = Phase::ALIGNING;
      searching = false;
    } else if (search_limit_held_) {
      result_.reason = "SEARCH_LIMIT_HOLD";
      return result_;
    } else if (forward_offset >= params_.forward.approach_offset_limit_m) {
      fail("BOX_NOT_FOUND");
      return result_;
    }
  }
  if (search_budget && !searching && axial_compression >= 10.0) {
    approach_at_contact_ = forward_offset;
    start_position_reference_ = input.position_reference;
    previous_forward_offset_ = forward_offset = 0.0;
    contact_budget_started_ = true;
    search_budget = false;
  }
  if (suction_held_) {
    result_.reason = "SUCTION_HOLD";
    if (result_.phase != Phase::ALIGNED_CANDIDATE) { return result_; }
  }
  if (tension_limit_n_ > 0.0 && params_.forward.continuous_search) {
    result_.valve_min_axial_n = std::min(result_.valve_min_axial_n, axial_compression);
    if (axial_compression < params_.contact_force_off && !result_.valve_hold) {
      result_.valve_hold = true;
      valve_hold_started_ = input.now;
    }
    if (result_.valve_hold) {
      result_.valve_hold_s = input.now - valve_hold_started_;
      result_.valve_pressure_recovered |= axial_compression >= params_.contact_force_on;
      forward_velocity_ = 0.0;
      velocity_.fill(0.0);
      if (result_.valve_hold_s >= 3.0) { fail("VALVE_HOLD_TIMEOUT"); return result_; }
      if (result_.phase != Phase::ALIGNED_CANDIDATE) {
        result_.reason = "VALVE_HOLD";
        result_.emit = true;  // Fresh, qualified zero demand.
        return result_;
      }
    }
  }
  if (!params_.forward.continuous_search && result_.phase == Phase::WAIT_CONTACT) {
    if (contact_) {
      result_.phase = Phase::WAIT_SETTLED;
      result_.reason = "APPROACH_STOP_REQUIRED";
    }
    return result_;
  }
  if (force_only_stop) {
    const auto & forward = params_.forward;
    bool seated = false;
    if (params_.seat_average_window_s > 0.0 &&
        (result_.phase == Phase::ALIGNING || result_.phase == Phase::ALIGNED_CANDIDATE)) {
      seat_samples_.emplace_back(input.now, std::array<double, 1>{axial_compression});
      const double width = params_.seat_average_window_s;
      const double oldest = input.now - params_.seat_required_windows * width;
      while (seat_samples_.size() > 1 && seat_samples_[1].first <= oldest) {
        seat_samples_.pop_front();
      }
      result_.seat_mean_force_n.reset();
      result_.seat_peak_to_peak_n.reset();
      result_.seat_valid_windows = 0;
      for (unsigned int i = 0; i < params_.seat_required_windows; ++i) {
        const double end = input.now - i * width;
        const auto stats = summarize(seat_samples_, end - width, end);
        if (!stats) { break; }
        if (i == 0) {
          result_.seat_mean_force_n = stats->mean[0];
          result_.seat_peak_to_peak_n = stats->range[0];
        }
        if (stats->mean[0] < params_.axial_force_min || stats->mean[0] > params_.axial_force_max ||
            (params_.seat_peak_to_peak_n > 0.0 && stats->range[0] > params_.seat_peak_to_peak_n)) {
          break;
        }
        ++result_.seat_valid_windows;
      }
      seated = result_.seat_valid_windows == params_.seat_required_windows;
    } else if (result_.phase == Phase::ALIGNING) {
      const bool in_band =
        std::abs(axial_compression - forward.target_force_n) <= forward.aligned_force_error_n;
      if (in_band && !stable_pending_) {stable_since_ = input.now;}
      stable_pending_ = in_band;
      seated = in_band && input.now - stable_since_ >= params_.stable_duration_s;
    }
    if (result_.phase == Phase::ALIGNED_CANDIDATE) {return result_;}
    if (result_.phase == Phase::ALIGNING && seated) {
      velocity_.fill(0.0);
      forward_velocity_ = 0.0;
      result_.phase = Phase::ALIGNED_CANDIDATE;
      result_.reason = "STABLE_FORCE_OUTPUT_STOPPED";
      return result_;
    }
  }
  const bool contact_alignment = contact_ &&
    axial >= params_.axial_force_min && axial <= params_.axial_force_max &&
    std::abs(filtered_[3]) <= params_.aligned_moment_roll &&
    std::abs(filtered_[4]) <= params_.aligned_moment_pitch &&
    (!params_.forward.enabled || std::abs(result_.forward_error_n) <= params_.forward.aligned_force_error_n);
  if (result_.phase == Phase::ALIGNED_CANDIDATE) {
    if (contact_alignment) { return result_; }
    if (!params_.forward.enabled) {
      fail("ALIGNMENT_LOST"); return result_;
    }
    // RPZ keeps regulating after reaching the candidate state; small load changes
    // resume correction. Loss of contact still follows the fault path below.
    result_.phase = Phase::ALIGNING;
    stable_pending_ = false;
  }
  if (!contact_ && !searching) {
    if (!contact_loss_pending_) {
      contact_lost_at_ = input.now;
      contact_loss_pending_ = true;
    }
    velocity_.fill(0.0);
    forward_velocity_ = 0.0;
    stable_pending_ = false;
    if (tension_limit_n_ > 0.0) {
      result_.reason = "VALVE_CONTACT_PAUSED";
      return result_;
    }
    result_.reason = "CONTACT_LOST_PENDING";
    if (input.now - contact_lost_at_ >= params_.contact_loss_timeout_s) {
      fail("CONTACT_LOST");
    }
    return result_;
  }
  contact_loss_pending_ = false;
  if (result_.phase == Phase::WAIT_SETTLED) {
    result_.reason = "APPROACH_STOP_REQUIRED";
    return result_;
  }
  Eigen::Vector2d desired(
    params_.gain_roll * deadzone(filtered_[3], params_.moment_deadband_roll),
    params_.gain_pitch * deadzone(filtered_[4], params_.moment_deadband_pitch));
  if (searching) { desired.setZero(); }
  if (!desired.allFinite()) {
    fail("NONFINITE_CORRECTION");
    return result_;
  }
  const double budget_dt = std::max(input.dt, params_.step_budget_dt_s);
  const double speed_limit = std::min(params_.max_angular_speed, params_.max_step_angle / budget_dt);
  if (desired.stableNorm() > speed_limit) {
    desired *= speed_limit / desired.stableNorm();
  }
  const Eigen::Vector2d previous(velocity_[0], velocity_[1]);
  Eigen::Vector2d change = desired - previous;
  const double max_change = params_.max_angular_acceleration * input.dt;
  if (change.stableNorm() > max_change) {
    change *= max_change / change.stableNorm();
  }
  const Eigen::Vector2d velocity = previous + change;
  const double speed = velocity.stableNorm();
  if (speed > speed_limit + 1e-12) {
    // A longer cycle can make step size and acceleration bounds incompatible.
    fail("STEP_ACCELERATION_CONFLICT");
    return result_;
  }
  double next_forward_velocity = 0.0;
  double forward_max_change = 0.0;
  if (params_.forward.enabled) {
    const auto & p = params_.forward;
    if (p.pending_compensation) {
      while (!pending_forward_.empty() && pending_forward_.front().first < input.now - p.delay_estimate_s) {
        pending_forward_.pop_front();
      }
    }
    double pending = 0.0;
    if (p.pending_compensation && !searching) {
      for (const auto & sent : pending_forward_) { pending += sent.second; }
    }
    result_.forward_pending_m = std::max(0.0, pending) * p.follow_ratio;
    result_.forward_force_pred_n = filtered_forward_ +
      p.stiffness_n_per_m * result_.forward_pending_m;
    double desired_forward = (searching ? p.gain_m_per_n_s : effective_gain_) *
      deadzone(p.target_force_n - result_.forward_force_pred_n, p.force_deadband_n);
    if (p.rotation_feedforward && !searching && contact_) {
      desired_forward += p.rotation_feedforward_gain *
        std::max(0.0, velocity.x() * filtered_[3] + velocity.y() * filtered_[4]) /
        std::max(axial_compression, 4.0);
    }
    if (!std::isfinite(desired_forward)) {
      fail("NONFINITE_FORWARD_CORRECTION"); return result_;
    }
    const double speed_cap = searching && p.top_suction() ?
      std::min(p.top_search_speed_mps, p.max_speed_mps) : p.max_speed_mps;
    const double limit = std::min(speed_cap, p.max_step_m / budget_dt);
    forward_max_change = p.max_acceleration_mps2 * input.dt;
    const double bounded = std::clamp(desired_forward, -limit, limit);
    next_forward_velocity = forward_velocity_ +
      std::clamp(bounded - forward_velocity_, -forward_max_change, forward_max_change);
    if (std::abs(next_forward_velocity) > limit + 1e-12) {
      fail("FORWARD_STEP_ACCELERATION_CONFLICT"); return result_;
    }
    // Keep the published velocity within the strict bound after rounding.
    next_forward_velocity = std::clamp(next_forward_velocity, -limit, limit);
  }
  const bool stable = contact_alignment && speed <= params_.aligned_angular_speed &&
    (!params_.forward.enabled || std::abs(next_forward_velocity) <= params_.forward.aligned_speed_mps);
  if (!force_only_stop && stable) {
    if (!stable_pending_) {
      stable_since_ = input.now;
      stable_pending_ = true;
    }
    if (input.now - stable_since_ >= params_.stable_duration_s && previous.norm() <= max_change &&
      std::abs(forward_velocity_) <= forward_max_change) {
      velocity_.fill(0.0);
      forward_velocity_ = 0.0;
      result_.phase = Phase::ALIGNED_CANDIDATE;
      result_.reason = "ALIGNED_CANDIDATE";
      return result_;
    }
  } else if (!force_only_stop) {
    stable_pending_ = false;
  }
  if (tension_limit_n_ > 0.0 && result_.phase == Phase::ALIGNING) {
    result_.reason = "ALIGNING";
  }
  const double angle = speed * input.dt;
  if (result_.cumulative_angle + angle > params_.max_cumulative_angle) {
    fail("CUMULATIVE_ANGLE_LIMIT");
    return result_;
  }
  // Local RPY is composed as R_current * Ry(delta_pitch) * Rx(delta_roll), with delta_yaw=0.
  const Eigen::Quaterniond target = orientation *
    Eigen::AngleAxisd(velocity.y() * input.dt, Eigen::Vector3d::UnitY()) *
    Eigen::AngleAxisd(velocity.x() * input.dt, Eigen::Vector3d::UnitX());
  if (initial.angularDistance(target) > params_.max_cumulative_angle) {
    fail("TARGET_ORIENTATION_LIMIT");
    return result_;
  }
  // Multiplication can round past the per-step limit even with a limited velocity.
  const double distance = std::clamp(next_forward_velocity * input.dt,
    -params_.forward.max_step_m, params_.forward.max_step_m);
  double valve_actual_forward = 0.0;
  if (valve_position_ && params_.forward.enabled) {
    const auto & axis = params_.forward.axis_reference;
    for (std::size_t i = 0; i < 3; ++i) {
      valve_actual_forward += axis[i] * (input.position_reference[i] - (*valve_position_)[i]);
    }
    valve_actual_forward /= std::hypot(axis[0], axis[1], axis[2]);
  }
  if (tension_limit_n_ > 0.0 && (valve_forward_budget_m_ <= 0.0 ||
      distance > valve_forward_budget_m_ ||
      valve_actual_forward + std::max(0.0, distance) >= valve_max_forward_m_)) {
    valve_forward_budget_m_ = 0.0;
    velocity_.fill(0.0);
    forward_velocity_ = 0.0;
    result_.reason = "VALVE_FORWARD_LIMIT_HOLD";
    return result_;
  }
  if (params_.forward.enabled) {
    if ((searching || search_budget) && (forward_offset + std::max(0.0, distance) +
          std::max(0.0, next_forward_velocity) * 0.25 >= params_.forward.approach_offset_limit_m)) {
      if (searching && params_.forward.hold_on_search_limit) {
        search_limit_held_ = true;
        forward_velocity_ = 0.0;
        result_.reason = "SEARCH_LIMIT_HOLD";
        return result_;
      }
      fail("BOX_NOT_FOUND");
      return result_;
    }
    if (!searching && !search_budget && std::abs(forward_offset + distance) > params_.forward.max_offset_m) {
      fail("FORWARD_TARGET_OFFSET_LIMIT"); return result_;
    }
    if (!searching && !search_budget && result_.cumulative_forward_m + std::abs(distance) > params_.forward.max_cumulative_m) {
      fail("FORWARD_CUMULATIVE_LIMIT"); return result_;
    }
  }
  if (tension_limit_n_ > 0.0) {valve_forward_budget_m_ -= std::max(0.0, distance);}
  velocity_ = {velocity.x(), velocity.y(), 0.0};
  result_.angular_velocity = velocity_;
  result_.delta_rpy = {velocity.x() * input.dt, velocity.y() * input.dt, 0.0};
  result_.cumulative_angle += angle;
  forward_velocity_ = next_forward_velocity;
  result_.forward_velocity_mps = next_forward_velocity;
  result_.delta_forward_m = distance;
  if (params_.forward.pending_compensation && distance != 0.0) {
    pending_forward_.emplace_back(input.now, distance);
  }
  if (!params_.forward.cumulative_from_feedback && !searching) {
    result_.cumulative_forward_m += std::abs(distance);
  }
  result_.emit = angle > 0.0 || distance != 0.0;
  result_.reason = "ALIGNING";
  return result_;
}

const Result & Core::result() const noexcept { return result_; }

bool Core::monitor_return()
{
  if (!suction_held_ || !contact_budget_started_ || !params_.forward.cumulative_from_feedback ||
    !params_.forward.enabled || returning_ ||
    (result_.phase != Phase::ALIGNING && result_.phase != Phase::ALIGNED_CANDIDATE)) {
    return false;
  }
  returning_ = true;
  clear_output(result_);
  return true;
}

bool Core::confirm_suction_hold()
{
  if (!params_.forward.hold_on_search_limit || params_.forward.expect_no_box ||
    (result_.phase != Phase::ALIGNING && result_.phase != Phase::ALIGNED_CANDIDATE)) {
    return false;
  }
  suction_held_ = true;
  clear_output(result_);
  return true;
}

}  // namespace integ_surface_alignment
