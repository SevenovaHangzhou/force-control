#include "integ_surface_alignment/node.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <utility>

namespace integ_surface_alignment
{
namespace
{
std::array<double, 3> cross(const std::array<double, 3> & a, const std::array<double, 3> & b)
{
  return {a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]};
}

std::array<double, 3> rotate(const std::array<double, 4> & q, const std::array<double, 3> & v)
{
  const std::array<double, 3> axis{q[0], q[1], q[2]};
  const auto first = cross(axis, v);
  const auto second = cross(axis, first);
  return {v[0] + 2.0 * (q[3] * first[0] + second[0]),
    v[1] + 2.0 * (q[3] * first[1] + second[1]),
    v[2] + 2.0 * (q[3] * first[2] + second[2])};
}

std::array<double, 4> orientation(const geometry_msgs::msg::PoseStamped & pose)
{
  const auto & q = pose.pose.orientation;
  return {q.x, q.y, q.z, q.w};
}
}  // namespace

SurfaceAlignmentNode::~SurfaceAlignmentNode() { release_resources(); }

SurfaceAlignmentNode::CallbackReturn SurfaceAlignmentNode::on_configure(const rclcpp_lifecycle::State &)
{
  try {
    release_resources();
    read_config();
    core_ = std::make_unique<Core>(policy_);
    const auto inputs = rclcpp::SensorDataQoS().keep_last(queue_depth_).durability_volatile();
    wrench_subscription_ = create_subscription<Wrench>(wrench_topic_, inputs,
      [this](Wrench::ConstSharedPtr message) { receive_wrench(std::move(message)); });
    pose_subscription_ = create_subscription<Pose>(pose_topic_, inputs,
      [this](Pose::ConstSharedPtr message) { receive_pose(std::move(message)); });
    output_ = create_publisher<Delta>("~/delta_rpy", rclcpp::QoS(1).best_effort().durability_volatile());
    translation_preview_ = create_publisher<Delta>(
      "~/delta_translation_preview", rclcpp::QoS(1).best_effort().durability_volatile());
    target_preview_ = create_publisher<Pose>(
      "~/target_pose_preview", rclcpp::QoS(1).best_effort().durability_volatile());
    status_ = create_publisher<diagnostic_msgs::msg::DiagnosticArray>("~/status", rclcpp::QoS(1).reliable());
    event_ = create_publisher<diagnostic_msgs::msg::DiagnosticArray>("~/event", rclcpp::QoS(10).reliable());
    event_->on_activate();
    valve_service_ = create_service<Trigger>("~/notify_valve_open",
      [this](const Trigger::Request::SharedPtr, Trigger::Response::SharedPtr response) {
        notify_valve(*response);
      });
    if (policy_.forward.hold_on_search_limit) {
      suction_hold_service_ = create_service<Trigger>("~/confirm_suction_hold",
        [this](const Trigger::Request::SharedPtr, Trigger::Response::SharedPtr response) {
          response->success = active_ && contact_wrench_stamp_ != 0 && input_error().empty() &&
            core_->confirm_suction_hold();
          response->message = response->success ? "SUCTION_HOLD" : "SUCTION_HOLD_REJECTED";
        });
    }
    start_service_ = create_service<Trigger>("~/start", [this](const Trigger::Request::SharedPtr,
        Trigger::Response::SharedPtr response) { start(*response); });
    confirm_service_ = create_service<Trigger>("~/confirm_contact_stop", [this](const Trigger::Request::SharedPtr,
        Trigger::Response::SharedPtr response) { confirm_contact_stop(*response); });
    stop_service_ = create_service<Trigger>("~/stop", [this](const Trigger::Request::SharedPtr,
        Trigger::Response::SharedPtr response) { stop(*response); });
    reset_service_ = create_service<Trigger>("~/reset", [this](const Trigger::Request::SharedPtr,
        Trigger::Response::SharedPtr response) { reset(*response); });
    status_->on_activate();
    timer_ = create_wall_timer(period_, [this]() { tick(); });
    configured_ = true;
    publish_status("INACTIVE");
    return CallbackReturn::SUCCESS;
  } catch (const std::exception & error) {
    RCLCPP_ERROR(get_logger(), "Surface alignment configuration rejected: %s", error.what());
    release_resources();
    return CallbackReturn::FAILURE;
  }
}

SurfaceAlignmentNode::CallbackReturn SurfaceAlignmentNode::on_activate(const rclcpp_lifecycle::State &)
{
  clear_inputs();
  core_->reset();
  input_floor_ = now().nanoseconds();
  last_clock_ = input_floor_;
  active_ = true;
  output_->on_activate();
  translation_preview_->on_activate();
  target_preview_->on_activate();
  publish_status("WAIT_INPUTS");
  return CallbackReturn::SUCCESS;
}

SurfaceAlignmentNode::CallbackReturn SurfaceAlignmentNode::on_deactivate(const rclcpp_lifecycle::State &)
{
  active_ = false;
  core_->stop();
  output_->on_deactivate();
  translation_preview_->on_deactivate();
  target_preview_->on_deactivate();
  clear_inputs();
  publish_status("INACTIVE");
  return CallbackReturn::SUCCESS;
}

SurfaceAlignmentNode::CallbackReturn SurfaceAlignmentNode::on_cleanup(const rclcpp_lifecycle::State &)
{
  release_resources();
  return CallbackReturn::SUCCESS;
}

SurfaceAlignmentNode::CallbackReturn SurfaceAlignmentNode::on_shutdown(const rclcpp_lifecycle::State &)
{
  release_resources();
  return CallbackReturn::SUCCESS;
}

SurfaceAlignmentNode::CallbackReturn SurfaceAlignmentNode::on_error(const rclcpp_lifecycle::State &)
{
  release_resources();
  return CallbackReturn::SUCCESS;
}

void SurfaceAlignmentNode::clear_inputs()
{
  clear_session();
  tare_cache_.clear();
  wrench_observation_ = {};
  pose_observation_ = {};
  wrench_ = Wrench{};
  pose_ = Pose{};
  consumed_stamp_ = 0;
  contact_wrench_stamp_ = 0;
  contact_pose_stamp_ = 0;
  output_stamp_ = 0;
  expires_at_ = 0;
  output_valid_ = false;
  forward_samples_.clear();
}

void SurfaceAlignmentNode::release_resources()
{
  active_ = false;
  configured_ = false;
  if (timer_) { timer_->cancel(); }
  timer_.reset();
  start_service_.reset(); confirm_service_.reset(); stop_service_.reset(); reset_service_.reset();
  valve_service_.reset(); event_.reset();
  suction_hold_service_.reset();
  wrench_subscription_.reset(); pose_subscription_.reset();
  output_.reset(); status_.reset(); core_.reset();
  translation_preview_.reset(); target_preview_.reset();
  clear_inputs();
}

double SurfaceAlignmentNode::seconds(SteadyClock::time_point time)
{
  return std::chrono::duration<double>(time.time_since_epoch()).count();
}

void SurfaceAlignmentNode::fail(const std::string & reason)
{
  output_valid_ = false;
  if (core_ && core_->result().phase != Phase::FAULT) {
    core_->fail(reason);
    publish_event(reason);
    clear_session(false);
  }
}

bool SurfaceAlignmentNode::observe_clock()
{
  const auto current = now().nanoseconds();
  if (current < last_clock_ || current < 0) {
    fail("ROS_CLOCK_ROLLBACK");
    return false;
  }
  last_clock_ = current;
  return true;
}

bool SurfaceAlignmentNode::accept_stamp(Observation & observation, const builtin_interfaces::msg::Time & stamp)
{
  const auto stamp_ns = static_cast<std::int64_t>(stamp.sec) * 1000000000LL + stamp.nanosec;
  const auto current = now().nanoseconds();
  if (stamp.sec < 0 || stamp.nanosec >= 1000000000U) { fail("INVALID_STAMP"); return false; }
  // Delayed packets from before activation/reset/start cannot participate in the new session.
  if (stamp_ns < input_floor_) { return false; }
  if (observation.present && stamp_ns == observation.stamp) { ++duplicates_; return false; }
  if (observation.present && stamp_ns < observation.stamp) { fail("STAMP_REGRESSION"); return false; }
  if (stamp_ns > current) { fail("FUTURE_STAMP"); return false; }
  if (current - stamp_ns > input_timeout_.count()) {
    if (!taring_) { fail("SOURCE_STALE"); }
    return false;
  }
  observation = {stamp_ns, SteadyClock::now(), true};
  return true;
}

void SurfaceAlignmentNode::receive_wrench(Wrench::ConstSharedPtr message)
{
  if (!active_ || !observe_clock() || core_->result().phase == Phase::FAULT) { return; }
  if (!accept_stamp(wrench_observation_, message->header.stamp)) { return; }
  const auto & w = message->wrench;
  const std::array<double, 6> values{w.force.x, w.force.y, w.force.z, w.torque.x, w.torque.y, w.torque.z};
  if (message->header.frame_id != input_frame_) { fail("WRENCH_FRAME_MISMATCH"); return; }
  if (!std::all_of(values.begin(), values.end(), [](double v) { return std::isfinite(v); })) {
    fail("NONFINITE_WRENCH"); return;
  }
  wrench_ = *message;
  if (ended_) { return; }
  const auto tension = valve_notified_ ? valve_tension_n_ : 0.0;
  const auto error = validate_wrench(policy_, transformed_wrench(), tension);
  if (!error.empty()) { fail(error); return; }
  if (taring_) {
    collect_tare(transformed_wrench());
    return;
  }
  if (sliding_tare_ && core_->result().phase == Phase::IDLE && tare_duration_s_ > 0.0) {
    if (!input_error().empty()) {
      tare_cache_.clear();
    } else {
      const auto stamp = wrench_observation_.stamp;
      if (!tare_cache_.empty() && stamp-tare_cache_.back().stamp > input_timeout_.count()) {
        tare_cache_.clear();
      }
      tare_cache_.push_back({stamp, transformed_wrench(), pose_});
      const auto oldest = stamp - static_cast<std::int64_t>(tare_duration_s_ * 1e9);
      while (tare_cache_.size() > 2 && tare_cache_[1].stamp <= oldest) { tare_cache_.pop_front(); }
      while (tare_cache_.size() > 2048) { tare_cache_.pop_front(); }
    }
  }
  const auto corrected = corrected_wrench();
  const auto phase = core_->result().phase;
  if (phase != Phase::IDLE) {
    const double axial = policy_.axial_force_sign * corrected[2];
    axial_peak_n_ = std::max(axial_peak_n_.value_or(axial), axial);
    if (phase == Phase::WAIT_CONTACT && policy_.forward.continuous_search) {
      search_peak_n_ = std::max(search_peak_n_.value_or(axial), axial);
    }
  }
  const auto corrected_error = validate_wrench(policy_, corrected, tension);
  if (!corrected_error.empty()) { fail(corrected_error); return; }
  if (policy_.forward.enabled && core_->result().phase != Phase::IDLE) {
    if (forward_samples_.size() >= queue_depth_) { fail("FORWARD_SYNC_QUEUE_OVERFLOW"); return; }
    forward_samples_.push_back({wrench_observation_.stamp, corrected});
    check_forward_samples();
  }
}

void SurfaceAlignmentNode::receive_pose(Pose::ConstSharedPtr message)
{
  if (!active_ || !observe_clock() || core_->result().phase == Phase::FAULT) { return; }
  if (!accept_stamp(pose_observation_, message->header.stamp)) { return; }
  if (message->header.frame_id != reference_frame_) { fail("POSE_FRAME_MISMATCH"); return; }
  auto q = orientation(*message);
  const auto & p = message->pose.position;
  if (!std::all_of(q.begin(), q.end(), [](double v) { return std::isfinite(v); }) ||
      !std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) {
    fail("NONFINITE_POSE"); return;
  }
  double norm2 = 0.0;
  for (const auto value : q) { norm2 += value * value; }
  if (!std::isfinite(norm2) || std::abs(norm2 - 1.0) > 1e-6) { fail("INVALID_QUATERNION"); return; }
  pose_ = *message;
  pose_.pose.orientation.x /= std::sqrt(norm2); pose_.pose.orientation.y /= std::sqrt(norm2);
  pose_.pose.orientation.z /= std::sqrt(norm2); pose_.pose.orientation.w /= std::sqrt(norm2);
  check_forward_samples();
}

void SurfaceAlignmentNode::check_forward_samples()
{
  if (!policy_.forward.enabled || !pose_observation_.present) { return; }
  // Every accepted wrench is checked before it can be overwritten by the next
  // sample. Callback order may differ; the bounded queue waits for a matching pose.
  while (!forward_samples_.empty()) {
    const auto & sample = forward_samples_.front();
    if (pose_observation_.stamp < sample.stamp - sync_tolerance_.count()) { return; }
    if (pose_observation_.stamp > sample.stamp + sync_tolerance_.count()) {
      fail("FORWARD_POSE_UNSYNCHRONIZED"); return;
    }
    try {
      const auto force = project_forward_force(policy_.forward, orientation(pose_), sample.wrench);
      if (forward_overload(policy_, force, valve_notified_ ? valve_tension_n_ : 0.0)) {
        fail("FORWARD_FORCE_LIMIT"); return;
      }
    } catch (const std::exception &) {
      fail("INVALID_FORWARD_INPUT"); return;
    }
    forward_samples_.pop_front();
  }
}

std::string SurfaceAlignmentNode::input_error() const
{
  if (!wrench_observation_.present || !pose_observation_.present) { return "WAIT_INPUTS"; }
  const auto current = now().nanoseconds();
  const auto steady = SteadyClock::now();
  for (const auto * observation : {&wrench_observation_, &pose_observation_}) {
    if (current < observation->stamp || current - observation->stamp > input_timeout_.count()) {
      return "SOURCE_STALE";
    }
    if (steady - observation->received > input_timeout_) { return "RECEIPT_STALE"; }
  }
  const auto skew = std::abs(wrench_observation_.stamp - pose_observation_.stamp);
  if (skew > sync_tolerance_.count()) { return "POSE_UNSYNCHRONIZED"; }
  return "";
}

std::array<double, 6> SurfaceAlignmentNode::transformed_wrench() const
{
  const auto & w = wrench_.wrench;
  const std::array<double, 3> force{w.force.x, w.force.y, w.force.z};
  const auto lever = cross(r_sc_, force);
  const std::array<double, 3> moment{w.torque.x - lever[0], w.torque.y - lever[1], w.torque.z - lever[2]};
  const auto f = rotate(q_c_s_, force);
  const auto m = rotate(q_c_s_, moment);
  return {f[0], f[1], f[2], m[0], m[1], m[2]};
}

void SurfaceAlignmentNode::start(Trigger::Response & response)
{
  if (!active_) { response.message = "INACTIVE"; return; }
  if (!observe_clock() || core_->result().phase == Phase::FAULT) {
    response.message = core_->result().reason; return;
  }
  response.message = input_error();
  if (!response.message.empty()) { return; }
  if (taring_ || core_->result().phase != Phase::IDLE) {
    response.message = "SESSION_NOT_IDLE";
    return;
  }
  output_valid_ = false;
  ended_ = false;
  clear_session();
  const auto steady = SteadyClock::now();
  if (tare_duration_s_ > 0.0) {
    ++session_; sequence_ = 0;
    session_started_ = steady;
    input_floor_ = now().nanoseconds();
    taring_ = true;
    response.success = true;
    response.message = "TARE";
    if (sliding_tare_ && use_cached_tare()) { response.message = "TARE_CACHED"; }
    tare_cache_.clear();
    publish_status();
    return;
  }
  response.success = core_->start(seconds(steady), orientation(pose_),
    {pose_.pose.position.x, pose_.pose.position.y, pose_.pose.position.z});
  if (response.success) {
    ++session_; sequence_ = 0;
    last_step_ = steady; session_started_ = steady;
    consumed_stamp_ = wrench_observation_.stamp;
    contact_wrench_stamp_ = 0; contact_pose_stamp_ = 0;
    input_floor_ = now().nanoseconds();
    response.message = "WAIT_CONTACT";
  } else { response.message = core_->result().reason.empty() ? "SESSION_NOT_IDLE" : core_->result().reason; }
  publish_status();
}

void SurfaceAlignmentNode::confirm_contact_stop(Trigger::Response & response)
{
  if (!active_) { response.message = "INACTIVE"; return; }
  if (!observe_clock() || core_->result().phase != Phase::WAIT_SETTLED) {
    response.message = "NOT_WAITING_FOR_STOP"; return;
  }
  response.message = input_error();
  if (!response.message.empty()) { fail(response.message); return; }
  if (wrench_observation_.stamp <= contact_wrench_stamp_ || pose_observation_.stamp <= contact_pose_stamp_) {
    response.message = "POST_CONTACT_INPUT_REQUIRED"; return;
  }
  response.success = core_->confirm_stopped(seconds(SteadyClock::now()),
    std::array<double, 3>{pose_.pose.position.x, pose_.pose.position.y, pose_.pose.position.z});
  response.message = core_->result().reason;
  publish_status();
}

void SurfaceAlignmentNode::clear_session(bool clear_metrics)
{
  taring_ = tare_ready_ = valve_notified_ = in_window_ = false;
  in_hold_window_ = false;
  if (clear_metrics) {
    tare_ready_stamp_ = seated_stamp_ = 0;
    search_peak_n_.reset();
    axial_peak_n_.reset();
    seated_mean_n_.reset();
    held_mean_min_n_.reset();
    held_mean_max_n_.reset();
  }
  tare_source_ = "none";
  tare_latency_ms_ = 0.0;
  tare_count_ = 0;
  tare_first_stamp_ = tare_last_stamp_ = 0;
  tare_mean_.fill(0.0);
  tare_m2_.fill(0.0);
  tare_std_.fill(0.0);
}

std::array<double, 6> SurfaceAlignmentNode::corrected_wrench() const
{
  auto values = transformed_wrench();
  if (tare_ready_) {
    for (std::size_t i = 0; i < values.size(); ++i) { values[i] -= tare_mean_[i]; }
  }
  return values;
}

bool SurfaceAlignmentNode::use_cached_tare()
{
  if (tare_cache_.size() < 2 || !input_error().empty() ||
    (tare_cache_.back().stamp - tare_cache_.front().stamp) * 1e-9 < tare_duration_s_) {
    return false;
  }
  std::array<double, 6> mean{}, m2{}, stddev{};
  std::size_t count = 0;
  const auto & reference = pose_.pose.position;
  const auto & q = pose_.pose.orientation;
  for (const auto & item : tare_cache_) {
    const auto & p = item.pose.pose.position;
    const auto & r = item.pose.pose.orientation;
    const double dot = std::abs(q.x*r.x + q.y*r.y + q.z*r.z + q.w*r.w);
    if (std::hypot(reference.x-p.x, reference.y-p.y, reference.z-p.z) > 0.0002 ||
      2.0 * std::acos(std::clamp(dot, 0.0, 1.0)) > 0.00175) {
      return false;
    }
    ++count;
    for (std::size_t i=0; i<mean.size(); ++i) {
      const double delta = item.force[i] - mean[i];
      mean[i] += delta / count;
      m2[i] += delta * (item.force[i] - mean[i]);
    }
  }
  if (std::hypot(mean[0], mean[1], mean[2]) > tare_force_limit_n_) { return false; }
  for (std::size_t i=0; i<mean.size(); ++i) {
    stddev[i] = std::sqrt(std::max(0.0, m2[i] / count));
    if (stddev[i] > (i < 3 ? tare_force_std_n_ : tare_moment_std_nm_)) { return false; }
  }
  const auto steady = SteadyClock::now();
  if (!core_->start(seconds(steady), orientation(pose_),
    {reference.x, reference.y, reference.z})) { return false; }
  tare_mean_ = mean;
  tare_std_ = stddev;
  tare_count_ = count;
  tare_ready_ = true;
  taring_ = false;
  tare_source_ = "sliding";
  tare_ready_stamp_ = now().nanoseconds();
  tare_latency_ms_ = std::chrono::duration<double, std::milli>(steady-session_started_).count();
  consumed_stamp_ = wrench_observation_.stamp;
  last_step_ = steady;
  return true;
}

void SurfaceAlignmentNode::collect_tare(const std::array<double, 6> & sample)
{
  const auto stamp = wrench_observation_.stamp;
  const bool interrupted = !pose_observation_.present ||
    pose_observation_.stamp < input_floor_ || !input_error().empty() ||
    (tare_count_ != 0 && stamp - tare_last_stamp_ > input_timeout_.count());
  if (interrupted) {
    tare_count_ = 0;
    tare_mean_.fill(0.0);
    tare_m2_.fill(0.0);
    tare_std_.fill(0.0);
    return;
  }
  tare_last_stamp_ = stamp;
  if (tare_count_ == 0) { tare_first_stamp_ = stamp; }
  ++tare_count_;
  for (std::size_t i = 0; i < sample.size(); ++i) {
    const double delta = sample[i] - tare_mean_[i];
    tare_mean_[i] += delta / tare_count_;
    tare_m2_[i] += delta * (sample[i] - tare_mean_[i]);
    tare_std_[i] = std::sqrt(std::max(0.0, tare_m2_[i] / tare_count_));
  }
  if ((stamp - tare_first_stamp_) * 1e-9 < tare_duration_s_) {return;}
  if (std::hypot(tare_mean_[0], tare_mean_[1], tare_mean_[2]) > tare_force_limit_n_) {
    fail("TARE_CONTACT"); return;
  }
  for (std::size_t i = 0; i < sample.size(); ++i) {
    if (tare_std_[i] > (i < 3 ? tare_force_std_n_ : tare_moment_std_nm_)) {
      fail("TARE_UNSTABLE"); return;
    }
  }
  if (const auto error = input_error(); !error.empty()) {fail(error); return;}
  const auto steady = SteadyClock::now();
  if (!core_->start(seconds(steady), orientation(pose_),
    {pose_.pose.position.x, pose_.pose.position.y, pose_.pose.position.z})) {
    if (core_->result().phase == Phase::FAULT) { publish_event(core_->result().reason); }
    clear_session();
    return;
  }
  taring_ = false;
  tare_ready_ = true;
  tare_source_ = "resampled";
  tare_latency_ms_ = std::chrono::duration<double, std::milli>(steady-session_started_).count();
  consumed_stamp_ = stamp;
  tare_ready_stamp_ = now().nanoseconds();
  last_step_ = steady;
}

void SurfaceAlignmentNode::notify_valve(Trigger::Response & response)
{
  if (!active_) { response.message = "INACTIVE"; return; }
  const auto phase = core_->result().phase;
  if (phase != Phase::WAIT_SETTLED && phase != Phase::ALIGNING &&
      phase != Phase::ALIGNED_CANDIDATE) {
    response.message = "VALVE_PHASE_INVALID"; return;
  }
  if (valve_tension_n_ <= 0.0) {
    response.message = "VALVE_TENSION_LIMIT_UNCONFIGURED"; return;
  }
  if (!observe_clock()) { response.message = core_->result().reason; return; }
  response.message = input_error();
  if (!response.message.empty()) {return;}
  response.success = core_->notify_valve(valve_tension_n_, valve_forward_m_,
    std::array<double, 3>{pose_.pose.position.x, pose_.pose.position.y, pose_.pose.position.z});
  if (response.success) { valve_notified_ = true; }
  response.message = response.success ? "VALVE_NOTIFIED" : "VALVE_PHASE_INVALID";
  publish_status();
}

void SurfaceAlignmentNode::stop(Trigger::Response & response)
{
  core_->stop();
  clear_inputs();
  input_floor_ = now().nanoseconds();
  response.success = true;
  ended_ = true;
  response.message = "LOCAL_OUTPUT_STOPPED";
  publish_status();
}

void SurfaceAlignmentNode::reset(Trigger::Response & response)
{
  if (core_->result().phase != Phase::FAULT && core_->result().phase != Phase::IDLE) {
    response.message = "STOP_BEFORE_RESET"; return;
  }
  core_->reset();
  clear_inputs();
  input_floor_ = now().nanoseconds();
  last_clock_ = input_floor_;
  response.success = true;
  ended_ = false;
  response.message = "WAIT_FRESH_INPUTS";
  publish_status();
}

void SurfaceAlignmentNode::tick()
{
  output_valid_ = false;
  if (!active_) { publish_status("INACTIVE"); return; }
  if (!observe_clock() || core_->result().phase == Phase::FAULT) { publish_status(); return; }
  const auto phase = core_->result().phase;
  if (phase == Phase::IDLE && !taring_) { publish_status(ended_ ? "" : input_error()); return; }
  if (taring_) {
    if (SteadyClock::now() - session_started_ > std::chrono::seconds(3)) {
      fail("TARE_TIMEOUT");
    }
    publish_status();
    return;
  }
  if (std::chrono::duration<double>(SteadyClock::now() - session_started_).count() > policy_.operation_timeout_s) {
    fail("OPERATION_TIMEOUT"); publish_status(); return;
  }
  const auto error = input_error();
  if (!error.empty()) { fail(error); publish_status(); return; }
  if (!forward_samples_.empty()) {
    if (now().nanoseconds() - forward_samples_.front().stamp > input_timeout_.count()) {
      fail("FORWARD_POSE_TIMEOUT");
    }
    publish_status("WAIT_FORWARD_POSE"); return;
  }
  if (wrench_observation_.stamp == consumed_stamp_) { publish_status("WAIT_NEW_SAMPLE"); return; }
  const auto steady = SteadyClock::now();
  Input input;
  input.wrench = corrected_wrench();
  input.session_tared = tare_ready_;
  input.orientation_xyzw = orientation(pose_);
  input.position_reference = {pose_.pose.position.x, pose_.pose.position.y, pose_.pose.position.z};
  if (policy_.forward.enabled) {
    try {
      input.forward_force_n = project_forward_force(policy_.forward, input.orientation_xyzw, input.wrench);
    } catch (const std::exception &) {
      fail("INVALID_FORWARD_INPUT"); publish_status(); return;
    }
    if (forward_overload(policy_, input.forward_force_n, valve_notified_ ? valve_tension_n_ : 0.0)) {
      fail(valve_notified_ && input.forward_force_n < -valve_tension_n_ ?
        "VALVE_TENSION_LIMIT" : "FORWARD_FORCE_LIMIT"); publish_status(); return;
    }
  }
  input.now = seconds(steady);
  input.dt = std::chrono::duration<double>(steady - last_step_).count();
  const double axial = policy_.axial_force_sign * input.wrench[2];
  const auto result = core_->step(input);
  if (result.phase == Phase::FAULT) {
    publish_event(result.reason);
    clear_session(false);
    publish_status();
    return;
  }
  const bool previous_window = in_window_;
  in_window_ = policy_.seat_average_window_s > 0.0 ?
    result.seat_mean_force_n.has_value() && *result.seat_mean_force_n >= policy_.axial_force_min &&
      *result.seat_mean_force_n <= policy_.axial_force_max :
    std::abs(axial - policy_.forward.target_force_n) <= policy_.forward.aligned_force_error_n;
  if (policy_.forward.stop_on_stable_force && phase == Phase::ALIGNED_CANDIDATE &&
      previous_window && !in_window_) {
    publish_event("SEAT_LOST");
  }
  if (result.reason == "STABLE_FORCE_OUTPUT_STOPPED" && phase != Phase::ALIGNED_CANDIDATE) {
    seated_stamp_ = wrench_observation_.stamp;
    seated_mean_n_ = result.seat_mean_force_n;
    publish_event("SEATED");
  }
  in_hold_window_ = false;
  if (result.phase == Phase::ALIGNED_CANDIDATE && result.seat_mean_force_n) {
    const double mean = *result.seat_mean_force_n;
    in_hold_window_ = mean >= policy_.seat_hold_min_n.value_or(policy_.axial_force_min) &&
      mean <= policy_.seat_hold_max_n.value_or(policy_.axial_force_max);
    held_mean_min_n_ = std::min(held_mean_min_n_.value_or(mean), mean);
    held_mean_max_n_ = std::max(held_mean_max_n_.value_or(mean), mean);
  }
  last_step_ = steady;
  consumed_stamp_ = wrench_observation_.stamp;
  if ((phase != Phase::WAIT_SETTLED && result.phase == Phase::WAIT_SETTLED) ||
      (policy_.forward.continuous_search && phase == Phase::WAIT_CONTACT && result.phase == Phase::ALIGNING)) {
    contact_wrench_stamp_ = wrench_observation_.stamp;
    contact_pose_stamp_ = pose_observation_.stamp;
    publish_event("CONTACT");
  }
  if (result.emit) {
    const auto source = wrench_observation_.stamp;
    if (now().nanoseconds() - source >= command_ttl_.count() ||
      source > std::numeric_limits<std::int64_t>::max() - command_ttl_.count()) {
      fail("COMMAND_EXPIRED"); publish_status(); return;
    }
    TargetPreview preview;
    try {
      if ((result.phase != Phase::ALIGNING &&
          !(policy_.forward.continuous_search && result.phase == Phase::WAIT_CONTACT)) ||
        !std::isfinite(result.forward_velocity_mps) || !std::isfinite(result.cumulative_forward_m) ||
        result.cumulative_forward_m < 0.0 ||
        (!policy_.forward.enabled && (result.forward_velocity_mps != 0.0 || result.cumulative_forward_m != 0.0)) ||
        (policy_.forward.enabled && (std::abs(result.forward_velocity_mps) > policy_.forward.max_speed_mps ||
          result.cumulative_forward_m > policy_.forward.max_cumulative_m))) {
        throw std::invalid_argument("invalid combined result");
      }
      preview = compose_target_preview(policy_.forward, input.position_reference,
        input.orientation_xyzw, result.delta_rpy, result.delta_forward_m);
    } catch (const std::exception &) {
      fail("INVALID_COMBINED_RESULT"); publish_status(); return;
    }
    Pose target;
    target.header = wrench_.header;
    target.header.frame_id = reference_frame_;
    target.pose.position.x = preview.position[0]; target.pose.position.y = preview.position[1];
    target.pose.position.z = preview.position[2];
    target.pose.orientation.x = preview.orientation_xyzw[0]; target.pose.orientation.y = preview.orientation_xyzw[1];
    target.pose.orientation.z = preview.orientation_xyzw[2]; target.pose.orientation.w = preview.orientation_xyzw[3];
    Delta translation;
    translation.header = target.header;
    translation.vector.x = preview.delta_translation[0]; translation.vector.y = preview.delta_translation[1];
    translation.vector.z = preview.delta_translation[2];
    // A single pose contains both corrections. Separate delta topics are observations, not a paired command.
    target_preview_->publish(target);
    translation_preview_->publish(translation);
    Delta message;
    message.header = wrench_.header;
    message.header.frame_id = cup_frame_;
    message.vector.x = result.delta_rpy[0]; message.vector.y = result.delta_rpy[1];
    message.vector.z = result.delta_rpy[2];
    output_->publish(message);
    output_stamp_ = source; expires_at_ = source + command_ttl_.count();
    ++sequence_; output_valid_ = true;
  }
  publish_status();
}

void SurfaceAlignmentNode::publish_event(const std::string & reason)
{
  if (!event_) {return;}
  diagnostic_msgs::msg::DiagnosticArray message;
  diagnostic_msgs::msg::DiagnosticStatus event;
  message.header.stamp = wrench_.header.stamp;
  event.name = get_node_base_interface()->get_fully_qualified_name();
  event.message = reason;
  diagnostic_msgs::msg::KeyValue session;
  session.key = "session";
  session.value = std::to_string(session_);
  event.values.push_back(session);
  message.status.push_back(std::move(event));
  event_->publish(message);
}

void SurfaceAlignmentNode::publish_status(const std::string & reason)
{
  if (!status_ || !core_) { return; }
  diagnostic_msgs::msg::DiagnosticArray message;
  message.header.stamp = now();
  diagnostic_msgs::msg::DiagnosticStatus status;
  const auto & result = core_->result();
  status.name = std::string(get_node_base_interface()->get_fully_qualified_name()) + "/alignment";
  status.hardware_id = "isolated_probe";
  status.level = result.phase == Phase::FAULT ? diagnostic_msgs::msg::DiagnosticStatus::ERROR :
    (output_valid_ ? diagnostic_msgs::msg::DiagnosticStatus::OK : diagnostic_msgs::msg::DiagnosticStatus::WARN);
  status.message = result.phase == Phase::FAULT ? result.reason : (reason.empty() ? result.reason : reason);
  const auto add = [&status](const std::string & key, const std::string & value) {
    diagnostic_msgs::msg::KeyValue entry; entry.key = key; entry.value = value;
    status.values.push_back(std::move(entry));
  };
  add("phase", taring_ ? "TARE" :
    (policy_.forward.continuous_search && result.phase == Phase::WAIT_CONTACT ? "SEARCHING" : phase_name(result.phase))); add("reason", status.message);
  add("tare_ready", tare_ready_ ? "true" : "false");
  add("tare_source", tare_source_);
  add("tare_latency_ms", std::to_string(tare_latency_ms_));
  add("valve_notified", valve_notified_ ? "true" : "false");
  add("valve_hold", result.valve_hold ? "true" : "false");
  add("valve_hold_s", std::to_string(result.valve_hold_s));
  add("valve_pressure_recovered", result.valve_pressure_recovered ? "true" : "false");
  if (std::isfinite(result.valve_min_axial_n)) {
    add("valve_min_axial_n", std::to_string(result.valve_min_axial_n));
  }
  add("valve_tension_limit_n", std::to_string(valve_tension_n_));
  const bool window_valid = result.phase != Phase::FAULT && reason != "WAIT_FORWARD_POSE";
  add("in_window", in_window_ && window_valid ? "true" : "false");
  add("in_entry_window", in_window_ && window_valid ? "true" : "false");
  add("in_hold_window", in_hold_window_ && window_valid ? "true" : "false");
  add("search_limit_held", result.reason == "SEARCH_LIMIT_HOLD" ? "true" : "false");
  add("expect_no_box", policy_.forward.expect_no_box ? "true" : "false");
  add("tare_ready_stamp_ns", std::to_string(tare_ready_stamp_));
  add("contact_stamp_ns", std::to_string(contact_wrench_stamp_));
  add("seated_stamp_ns", std::to_string(seated_stamp_));
  const auto add_force = [&add](const char * key, const std::optional<double> & value) {
    if (value) { add(key, std::to_string(*value)); }
  };
  add_force("search_peak_force_n", search_peak_n_);
  add_force("axial_peak_force_n", axial_peak_n_);
  add_force("seated_mean_force_n", seated_mean_n_);
  add_force("held_mean_min_n", held_mean_min_n_);
  add_force("held_mean_max_n", held_mean_max_n_);
  if (result.seat_mean_force_n) {
    add("seat_mean_force_n", std::to_string(*result.seat_mean_force_n));
  }
  add("contact_reported", contact_wrench_stamp_ != 0 ? "true" : "false");
  add("seated_reported", result.phase == Phase::ALIGNED_CANDIDATE &&
    policy_.forward.stop_on_stable_force ? "true" : "false");
  for (std::size_t i = 0; i < tare_mean_.size(); ++i) {
    add("tare_mean_" + std::to_string(i), std::to_string(tare_mean_[i]));
    add("tare_std_" + std::to_string(i), std::to_string(tare_std_[i]));
  }
  add("output_valid", output_valid_ ? "true" : "false");
  add("source_stamp_ns", std::to_string(wrench_observation_.stamp));
  add("pose_stamp_ns", std::to_string(pose_observation_.stamp));
  add("pose_skew_ns", std::to_string(std::abs(wrench_observation_.stamp - pose_observation_.stamp)));
  add("pose_synchronized", wrench_observation_.present && pose_observation_.present &&
    std::abs(wrench_observation_.stamp - pose_observation_.stamp) <= sync_tolerance_.count() ? "true" : "false");
  add("last_output_stamp_ns", std::to_string(output_stamp_));
  add("expires_at_ns", std::to_string(expires_at_));
  add("command_ttl_ns", std::to_string(command_ttl_.count()));
  add("session", std::to_string(session_)); add("sequence", std::to_string(sequence_));
  add("duplicate_samples", std::to_string(duplicates_));
  add("angular_velocity_roll", std::to_string(result.angular_velocity[0]));
  add("angular_velocity_pitch", std::to_string(result.angular_velocity[1]));
  add("angular_velocity_yaw", std::to_string(result.angular_velocity[2]));
  add("cumulative_angle_rad", std::to_string(result.cumulative_angle));
  add("forward_enabled", policy_.forward.enabled ? "true" : "false");
  add("forward_backend", policy_.forward.enabled ? "pressure_damper" : "disabled");
  add("translation_frame", reference_frame_);
  add("delta_forward_m", std::to_string(result.delta_forward_m));
  add("forward_velocity_mps", std::to_string(result.forward_velocity_mps));
  add("cumulative_forward_m", std::to_string(result.cumulative_forward_m));
  add("forward_force_n", std::to_string(result.forward_force_n));
  add("forward_pending_m", std::to_string(result.forward_pending_m));
  add("forward_force_pred_n", std::to_string(result.forward_force_pred_n));
  add("forward_error_n", std::to_string(result.forward_error_n));
  add("forward_pending_samples", std::to_string(forward_samples_.size()));
  if (wrench_observation_.present) {
    const auto w = corrected_wrench();
    add("cup_unfiltered_axial_force_n", std::to_string(policy_.axial_force_sign * w[2]));
    add("cup_unfiltered_lateral_force_n", std::to_string(std::hypot(w[0], w[1])));
    add("cup_unfiltered_moment_roll_nm", std::to_string(w[3]));
    add("cup_unfiltered_moment_pitch_nm", std::to_string(w[4]));
    add("cup_unfiltered_moment_yaw_nm", std::to_string(w[5]));
  }
  add("command_contract", "probe_only_pose_atomic_identity_not_bound");
  message.status.push_back(std::move(status));
  status_->publish(message);
}

}  // namespace integ_surface_alignment
