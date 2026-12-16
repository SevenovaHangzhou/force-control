#include "integ_surface_alignment/node.hpp"

#include <algorithm>
#include <cmath>
#include <set>
#include <stdexcept>
#include <vector>

namespace integ_surface_alignment
{
namespace
{
struct PolicyField
{
  const char * name;
  double Params::* member;
};
struct ForwardField
{
  const char * name;
  double ForwardParams::* member;
};
constexpr ForwardField forward_fields[]{
  {"force_sign", &ForwardParams::force_sign},
  {"target_force_n", &ForwardParams::target_force_n},
  {"force_deadband_n", &ForwardParams::force_deadband_n},
  {"aligned_force_error_n", &ForwardParams::aligned_force_error_n},
  {"force_limit_n", &ForwardParams::force_limit_n},
  {"gain_m_per_n_s", &ForwardParams::gain_m_per_n_s},
  {"max_speed_mps", &ForwardParams::max_speed_mps},
  {"max_acceleration_mps2", &ForwardParams::max_acceleration_mps2},
  {"max_step_m", &ForwardParams::max_step_m},
  {"max_cumulative_m", &ForwardParams::max_cumulative_m},
  {"max_offset_m", &ForwardParams::max_offset_m},
  {"aligned_speed_mps", &ForwardParams::aligned_speed_mps}};
constexpr PolicyField fields[]{
  {"gain_roll", &Params::gain_roll}, {"gain_pitch", &Params::gain_pitch},
  {"moment_deadband_roll", &Params::moment_deadband_roll},
  {"moment_deadband_pitch", &Params::moment_deadband_pitch},
  {"axial_force_sign", &Params::axial_force_sign},
  {"contact_force_on", &Params::contact_force_on},
  {"contact_force_off", &Params::contact_force_off},
  {"axial_force_min", &Params::axial_force_min}, {"axial_force_max", &Params::axial_force_max},
  {"axial_force_limit", &Params::axial_force_limit},
  {"lateral_force_max", &Params::lateral_force_max},
  {"moment_norm_max", &Params::moment_norm_max},
  {"aligned_moment_roll", &Params::aligned_moment_roll},
  {"aligned_moment_pitch", &Params::aligned_moment_pitch},
  {"aligned_angular_speed", &Params::aligned_angular_speed},
  {"stable_duration_s", &Params::stable_duration_s},
  {"contact_loss_timeout_s", &Params::contact_loss_timeout_s},
  {"operation_timeout_s", &Params::operation_timeout_s}, {"max_dt_s", &Params::max_dt_s},
  {"wrench_lowpass_hz", &Params::wrench_lowpass_hz},
  {"max_angular_speed", &Params::max_angular_speed},
  {"max_angular_acceleration", &Params::max_angular_acceleration},
  {"max_step_angle", &Params::max_step_angle},
  {"max_cumulative_angle", &Params::max_cumulative_angle}};
}  // namespace

SurfaceAlignmentNode::SurfaceAlignmentNode(const rclcpp::NodeOptions & options)
: LifecycleNode("surface_alignment", options)
{
  for (const auto * name :
       {"wrench_topic", "pose_topic", "input_frame", "cup_frame", "reference_frame"}) {
    declare_parameter<std::string>(name, "");
  }
  declare_parameter<std::vector<double>>("r_sc_m", std::vector<double>{});
  declare_parameter<std::vector<double>>("q_c_s_xyzw", std::vector<double>{});
  declare_parameter<double>("policy.seat_average_window_s", 0.0);
  declare_parameter<double>("policy.seat_peak_to_peak_n", 0.0);
  declare_parameter<int>("policy.seat_required_windows", 1);
  declare_parameter<bool>("forward.estimate_top_stiffness", false);
  declare_parameter<double>("forward.top_search_speed_mps", 0.01);
  declare_parameter<double>("forward.top_candidate_gain_m_per_n_s", 0.001);
  declare_parameter<double>("forward.top_stiffness_cap_n_per_m", 20000.0);
  for (const auto * name : {"policy.seat_hold_min_n", "policy.seat_hold_max_n"}) {
    declare_parameter<double>(name, 0.0);
  }
  declare_parameter<bool>("tare.validate_only", false);
  declare_parameter<double>("tare.duration_s", 0.0);
  declare_parameter<bool>("tare.sliding", false);
  declare_parameter<bool>("tare.mean_stability", false);
  declare_parameter<bool>("tare.stddev_sliding", false);
  declare_parameter<bool>("tare.allow_degraded", true);
  declare_parameter<std::string>("tare.trace_dir", "");
  declare_parameter<double>("tare.force_std_n", 0.5);
  declare_parameter<double>("tare.moment_std_nm", 0.05);
  declare_parameter<double>("tare.force_limit_n", 5.0);
  declare_parameter<double>("valve.max_forward_m", 0.01);
  declare_parameter<double>("valve.tension_limit_n", 0.0);
  declare_parameter<bool>("forward.enabled", false);
  declare_parameter<double>("policy.step_budget_dt_s", 0.0);
  declare_parameter<std::string>("surface_mode", "");
  declare_parameter<bool>("forward.stop_on_stable_force", false);
  declare_parameter<bool>("forward.cumulative_from_feedback", false);
  declare_parameter<bool>("forward.continuous_search", false);
  declare_parameter<bool>("forward.hold_on_search_limit", false);
  declare_parameter<bool>("forward.expect_no_box", false);
  declare_parameter<double>("forward.delay_estimate_s", 0.25);
  declare_parameter<double>("forward.stiffness_n_per_m", 600.0);
  declare_parameter<double>("forward.follow_ratio", 0.75);
  declare_parameter<double>("forward.rotation_feedforward_gain", 1.0);
  declare_parameter<bool>("forward.pending_compensation", false);
  declare_parameter<bool>("forward.rotation_feedforward", false);
  declare_parameter<double>("forward.approach_offset_limit_m", 0.0);
  declare_parameter<std::vector<double>>("forward.axis_reference", std::vector<double>{});
  declare_parameter<std::vector<double>>("forward.up_reference", std::vector<double>{});
  for (const auto & field : forward_fields) {
    declare_parameter(std::string("forward.") + field.name, rclcpp::ParameterType::PARAMETER_DOUBLE);
  }
  for (const auto * name : {"input_timeout_ms", "pose_sync_tolerance_ms", "command_ttl_ms"}) {
    declare_parameter(name, rclcpp::ParameterType::PARAMETER_DOUBLE);
  }
  for (const auto & field : fields) {
    declare_parameter(std::string("policy.") + field.name, rclcpp::ParameterType::PARAMETER_DOUBLE);
  }
  declare_parameter<std::int64_t>("update_period_ms", 20);
  declare_parameter<std::int64_t>("queue_depth", 8);
  parameter_guard_ = add_on_set_parameters_callback([this](const std::vector<rclcpp::Parameter> &) {
    rcl_interfaces::msg::SetParametersResult result;
    result.successful = !configured_;
    result.reason = configured_ ? "cleanup before changing configuration" : "";
    return result;
  });
}

void SurfaceAlignmentNode::read_config()
{
  const auto required_string = [this](const char * name) {
    const auto value = get_parameter(name).as_string();
    if (value.empty() || value.size() > 256U || value.find("TBD") != std::string::npos) {
      throw std::invalid_argument(std::string("explicit parameter required: ") + name);
    }
    return value;
  };
  wrench_topic_ = required_string("wrench_topic");
  pose_topic_ = required_string("pose_topic");
  input_frame_ = required_string("input_frame");
  cup_frame_ = required_string("cup_frame");
  reference_frame_ = required_string("reference_frame");
  const auto translation = get_parameter("r_sc_m").as_double_array();
  const auto rotation = get_parameter("q_c_s_xyzw").as_double_array();
  const auto finite = [](double x) { return std::isfinite(x); };
  if (translation.size() != 3U || rotation.size() != 4U ||
    !std::all_of(translation.begin(), translation.end(), finite) ||
    !std::all_of(rotation.begin(), rotation.end(), finite)) {
    throw std::invalid_argument("explicit finite r_sc_m[3] and q_c_s_xyzw[4] required");
  }
  double norm2 = 0.0;
  for (const double x : rotation) { norm2 += x * x; }
  // Numerical normalization tolerance, not a robot motion threshold.
  if (!std::isfinite(norm2) || std::abs(norm2 - 1.0) > 1e-6) {
    throw std::invalid_argument("q_c_s_xyzw must be a unit quaternion");
  }
  std::copy(translation.begin(), translation.end(), r_sc_.begin());
  for (std::size_t i = 0; i < q_c_s_.size(); ++i) { q_c_s_[i] = rotation[i] / std::sqrt(norm2); }
  if (input_frame_ == cup_frame_ &&
      (std::any_of(r_sc_.begin(), r_sc_.end(), [](double x) { return x != 0.0; }) ||
       std::abs(q_c_s_[0]) > 1e-12 || std::abs(q_c_s_[1]) > 1e-12 ||
       std::abs(q_c_s_[2]) > 1e-12)) {
    throw std::invalid_argument("identical input and cup frames require an identity transform");
  }
  const auto duration = [this](const char * name) {
    const double value = get_parameter(name).as_double();
    if (!std::isfinite(value) || value < 0.000001 || value > 60000.0) {
      throw std::invalid_argument(std::string(name) + " must be finite and in [0.000001,60000]");
    }
    return std::chrono::nanoseconds(static_cast<std::int64_t>(value * 1e6));
  };
  input_timeout_ = duration("input_timeout_ms");
  sync_tolerance_ = duration("pose_sync_tolerance_ms");
  command_ttl_ = duration("command_ttl_ms");
  if (sync_tolerance_ > input_timeout_ || command_ttl_ > input_timeout_) {
    throw std::invalid_argument("pose synchronization and command TTL must not exceed input timeout");
  }
  const auto period = get_parameter("update_period_ms").as_int();
  const auto depth = get_parameter("queue_depth").as_int();
  if (period < 1 || period > 60000 || depth < 1 || depth > 1024) {
    throw std::invalid_argument("update_period_ms must be 1..60000 and queue_depth 1..1024");
  }
  period_ = std::chrono::milliseconds(period);
  queue_depth_ = static_cast<std::size_t>(depth);
  policy_.forward = ForwardParams{};
  policy_.step_budget_dt_s = get_parameter("policy.step_budget_dt_s").as_double();
  if (policy_.step_budget_dt_s != 0.0 &&
      policy_.step_budget_dt_s < std::chrono::duration<double>(period_).count()) {
    throw std::invalid_argument("step budget must cover the update period");
  }
  const auto mode = get_parameter("surface_mode").as_string();
  if (mode == "horizontal_side") {
    policy_.forward.surface_mode = SurfaceMode::HORIZONTAL_SIDE;
  } else if (mode == "top_suction") {
    policy_.forward.surface_mode = SurfaceMode::TOP_SUCTION;
  } else if (!mode.empty()) {
    throw std::invalid_argument("surface_mode must be horizontal_side or top_suction");
  }
  validate_only_ = get_parameter("tare.validate_only").as_bool();
  const bool r6 = wrench_topic_.rfind("/la77_net_wrench/", 0) == 0;
  if (r6 != validate_only_) {
    throw std::invalid_argument("r6 requires tare.validate_only and owns the only bias");
  }
  tare_duration_s_ = get_parameter("tare.duration_s").as_double();
  sliding_tare_ = get_parameter("tare.sliding").as_bool();
  stable_tare_ = get_parameter("tare.mean_stability").as_bool();
  stddev_tare_ = get_parameter("tare.stddev_sliding").as_bool();
  allow_degraded_tare_ = get_parameter("tare.allow_degraded").as_bool();
  tare_trace_dir_ = get_parameter("tare.trace_dir").as_string();
  tare_force_std_n_ = get_parameter("tare.force_std_n").as_double();
  tare_moment_std_nm_ = get_parameter("tare.moment_std_nm").as_double();
  tare_force_limit_n_ = get_parameter("tare.force_limit_n").as_double();
  if (validate_only_ && (!stddev_tare_ || allow_degraded_tare_)) {
    throw std::invalid_argument("r6 requires non-degraded precontact validation");
  }
  if ((stable_tare_ && (stddev_tare_ || tare_duration_s_ != 0.4)) ||
      (stddev_tare_ && tare_duration_s_ != 0.2) ||
      ((stable_tare_ || stddev_tare_) && (tare_force_limit_n_ > 5.0 ||
      tare_force_std_n_ > 2.0 || tare_moment_std_nm_ > 0.2))) {
    throw std::invalid_argument("invalid sliding tare mode, duration or limits");
  }
  valve_forward_m_ = get_parameter("valve.max_forward_m").as_double();
  valve_tension_n_ = get_parameter("valve.tension_limit_n").as_double();
  if (!std::isfinite(tare_duration_s_) || tare_duration_s_ < 0.0 ||
      !std::isfinite(valve_tension_n_) || valve_tension_n_ < 0.0) {
    throw std::invalid_argument("invalid tare or valve configuration");
  }
  for (const auto value : {tare_force_std_n_, tare_moment_std_nm_, tare_force_limit_n_, valve_forward_m_}) {
    if (!std::isfinite(value) || value <= 0.0) {
      throw std::invalid_argument("invalid tare or valve limit");
    }
  }
  policy_.seat_average_window_s = get_parameter("policy.seat_average_window_s").as_double();
  policy_.seat_peak_to_peak_n = get_parameter("policy.seat_peak_to_peak_n").as_double();
  const auto windows = get_parameter("policy.seat_required_windows").as_int();
  if (windows < 1 || windows > 10) { throw std::invalid_argument("invalid number of seat windows"); }
  policy_.seat_required_windows = static_cast<unsigned int>(windows);
  policy_.forward.estimate_top_stiffness = get_parameter("forward.estimate_top_stiffness").as_bool();
  policy_.forward.top_search_speed_mps = get_parameter("forward.top_search_speed_mps").as_double();
  policy_.forward.top_candidate_gain_m_per_n_s =
    get_parameter("forward.top_candidate_gain_m_per_n_s").as_double();
  policy_.forward.top_stiffness_cap_n_per_m = get_parameter("forward.top_stiffness_cap_n_per_m").as_double();
  for (const auto val : {policy_.forward.top_search_speed_mps,
      policy_.forward.top_candidate_gain_m_per_n_s, policy_.forward.top_stiffness_cap_n_per_m}) {
    if (!std::isfinite(val) || val <= 0.0) { throw std::invalid_argument("invalid top suction candidate"); }
  }
  const auto optional_double = [this](const char * name) -> std::optional<double> {
    const double value = get_parameter(name).as_double();
    if (value == 0.0) { return std::nullopt; }
    return value;
  };
  policy_.seat_hold_min_n = optional_double("policy.seat_hold_min_n");
  policy_.seat_hold_max_n = optional_double("policy.seat_hold_max_n");
  policy_.forward.enabled = get_parameter("forward.enabled").as_bool();
  policy_.forward.stop_on_stable_force = get_parameter("forward.stop_on_stable_force").as_bool();
  policy_.forward.cumulative_from_feedback = get_parameter("forward.cumulative_from_feedback").as_bool();
  policy_.forward.continuous_search = get_parameter("forward.continuous_search").as_bool();
  policy_.forward.hold_on_search_limit = get_parameter("forward.hold_on_search_limit").as_bool();
  policy_.forward.expect_no_box = get_parameter("forward.expect_no_box").as_bool();
  policy_.forward.delay_estimate_s = get_parameter("forward.delay_estimate_s").as_double();
  policy_.forward.stiffness_n_per_m = get_parameter("forward.stiffness_n_per_m").as_double();
  policy_.forward.follow_ratio = get_parameter("forward.follow_ratio").as_double();
  policy_.forward.rotation_feedforward_gain = get_parameter("forward.rotation_feedforward_gain").as_double();
  policy_.forward.pending_compensation = get_parameter("forward.pending_compensation").as_bool();
  policy_.forward.rotation_feedforward = get_parameter("forward.rotation_feedforward").as_bool();
  policy_.forward.approach_offset_limit_m = get_parameter("forward.approach_offset_limit_m").as_double();
  if (policy_.forward.enabled) {
    const auto axis = get_parameter("forward.axis_reference").as_double_array();
    const auto up = get_parameter("forward.up_reference").as_double_array();
    if (axis.size() != 3U || up.size() != 3U) {
      throw std::invalid_argument("explicit forward.axis_reference[3] and forward.up_reference[3] required");
    }
    std::copy(axis.begin(), axis.end(), policy_.forward.axis_reference.begin());
    std::copy(up.begin(), up.end(), policy_.forward.up_reference.begin());
    for (const auto & field : forward_fields) {
      policy_.forward.*(field.member) = get_parameter(std::string("forward.") + field.name).as_double();
    }
  }
  for (const auto & field : fields) {
    policy_.*(field.member) = get_parameter(std::string("policy.") + field.name).as_double();
  }
  const auto error = validate_params(policy_);
  if (!error.empty()) { throw std::invalid_argument(error); }
  if (std::chrono::duration<double>(period_).count() > policy_.max_dt_s) {
    throw std::invalid_argument("update period exceeds policy.max_dt_s");
  }
  // Reject aliases, including remappings, before allocating any communication resources.
  std::set<std::string> topics;
  for (const auto & name : {wrench_topic_, pose_topic_, std::string("~/delta_rpy"),
      std::string("~/delta_translation_preview"), std::string("~/target_pose_preview"), std::string("~/status")}) {
    if (!topics.insert(get_node_topics_interface()->resolve_topic_name(name)).second) {
      throw std::invalid_argument("input and output topics must be distinct");
    }
  }
}

}  // namespace integ_surface_alignment
