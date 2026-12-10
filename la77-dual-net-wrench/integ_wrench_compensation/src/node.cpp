#include "integ_wrench_compensation/node.hpp"
#include "la77_recorder.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <set>
#include <utility>

namespace integ_wrench_compensation
{

WrenchCompensationNode::~WrenchCompensationNode()
{
  release_resources();
}

WrenchCompensationNode::CallbackReturn WrenchCompensationNode::on_configure(
  const rclcpp_lifecycle::State &)
{
  try {
    release_resources();
    if (get_parameter("la77_recorder.enabled").as_bool()) {
      la77_recorder_ = std::make_shared<La77RecorderPath>(*this);
      configured_ = true;
      return CallbackReturn::SUCCESS;
    }
    read_config();
    const auto qos = rclcpp::SensorDataQoS().keep_last(queue_depth_);
    for (std::size_t i = 0; i < channels_.size(); ++i) {
      auto & channel = channels_[i];
      if (!observation_only_) {
        // W01 factory is deliberately called: the supplied skeleton returns nullptr.
        channel.backend = create_backend(channel.backend_configuration, channel.backend_reason);
        if (channel.backend && channel.backend_reason.empty()) {
          channel.backend_reason = "STATIC_RESOURCES_VERIFIED";
        }
        // 会话控制服务只转发现场的确认；是否接受由后端按当前会话和数据决定。
        channel.confirm_service = create_service<Trigger>(
          "~/channels/" + channel.name + "/confirm_startup_bias",
          [this, i](const std::shared_ptr<Trigger::Request>, std::shared_ptr<Trigger::Response> response) {
            handle_session_request(i, false, *response);
          });
        channel.validate_service = create_service<Trigger>(
          "~/channels/" + channel.name + "/validate_net_wrench",
          [this, i](const std::shared_ptr<Trigger::Request>, std::shared_ptr<Trigger::Response> response) {
            handle_session_request(i, true, *response);
          });
        channel.output =
          create_publisher<Wrench>("~/channels/" + channel.name + "/external_wrench", qos);
        if (!channel.tcp_frame.empty()) {
          channel.tcp_output =
            create_publisher<Wrench>("~/channels/" + channel.name + "/external_wrench_tcp", qos);
        }
      } else {
        channel.backend_reason = "OBSERVATION_ONLY";
      }
      channel.counter_history.reserve(queue_depth_);
      channel.measured_output =
        create_publisher<Wrench>("~/channels/" + channel.name + "/measured_wrench", qos);
      channel.measured_state_output =
        create_publisher<SensorState>("~/channels/" + channel.name + "/measured_state", qos);
      channel.wrench_subscription = create_subscription<Wrench>(
        channel.wrench_topic, qos,
        [this, i](Wrench::ConstSharedPtr message) { receive_wrench(i, std::move(message)); });
      channel.state_subscription = create_subscription<SensorState>(
        channel.state_topic, qos,
        [this, i](SensorState::ConstSharedPtr message) { receive_state(i, std::move(message)); });
    }
    if (!observation_only_) {
      joint_subscription_ = create_subscription<Joints>(
        joint_topic_, qos,
        [this](Joints::ConstSharedPtr message) { receive_joints(std::move(message)); });
      joint_history_.reserve(queue_depth_);
    }
    diagnostics_ = create_publisher<diagnostic_msgs::msg::DiagnosticArray>(
      "~/diagnostics", rclcpp::QoS(1).reliable());
    // Diagnostics remain available while configured but inactive.
    diagnostics_->on_activate();
    diagnostic_timer_ = create_wall_timer(diagnostic_period_, [this]() { publish_diagnostics(); });
    configured_ = true;
    publish_diagnostics();
    return CallbackReturn::SUCCESS;
  } catch (const std::exception & error) {
    RCLCPP_ERROR(get_logger(), "Wrench configuration rejected: %s", error.what());
    release_resources();
    return CallbackReturn::FAILURE;
  }
}

WrenchCompensationNode::CallbackReturn WrenchCompensationNode::on_activate(
  const rclcpp_lifecycle::State &)
{
  reset_observations();
  activation_stamp_ = now().nanoseconds();
  last_clock_ = activation_stamp_;
  active_ = true;
  if (la77_recorder_) {la77_recorder_->activate();}
  for (auto & channel : channels_) {
    channel.measured_output->on_activate();
    channel.measured_state_output->on_activate();
    if (channel.output) { channel.output->on_activate(); }
    if (channel.tcp_output) {
      channel.tcp_output->on_activate();
    }
  }
  publish_diagnostics();
  return CallbackReturn::SUCCESS;
}

WrenchCompensationNode::CallbackReturn WrenchCompensationNode::on_deactivate(
  const rclcpp_lifecycle::State &)
{
  active_ = false;
  if (la77_recorder_) {la77_recorder_->deactivate();}
  for (auto & channel : channels_) {
    channel.measured_output->on_deactivate();
    channel.measured_state_output->on_deactivate();
    if (channel.output) { channel.output->on_deactivate(); }
    if (channel.tcp_output) {
      channel.tcp_output->on_deactivate();
    }
  }
  reset_observations();
  publish_diagnostics();
  return CallbackReturn::SUCCESS;
}

WrenchCompensationNode::CallbackReturn WrenchCompensationNode::on_cleanup(
  const rclcpp_lifecycle::State &)
{
  release_resources();
  return CallbackReturn::SUCCESS;
}

WrenchCompensationNode::CallbackReturn WrenchCompensationNode::on_shutdown(
  const rclcpp_lifecycle::State &)
{
  release_resources();
  return CallbackReturn::SUCCESS;
}

WrenchCompensationNode::CallbackReturn WrenchCompensationNode::on_error(
  const rclcpp_lifecycle::State &)
{
  release_resources();
  return CallbackReturn::SUCCESS;
}

void WrenchCompensationNode::reset_observations()
{
  ++generation_;
  joints_observation_ = {};
  joints_.reset();
  joint_history_.clear();
  for (auto & channel : channels_) {
    channel.wrench = {};
    if (channel.backend) { channel.backend->reset_session(generation_); }
    channel.state = {};
    channel.raw_observation = {};
    channel.raw_values.reset();
    channel.raw_counter.reset();
    channel.measured.reset();
    channel.counter.reset();
    channel.counter_reset = false;
    channel.counter_changed = {};
    channel.duplicates = 0;
    channel.counter_history.clear();
    channel.prepared_stamp_ns = 0;
    channel.prepared_counter.reset();
    channel.published_stamp_ns = 0;
    channel.published_counter.reset();
    channel.output_valid = false;
    channel.settled_at = {};
    channel.processing_reason = observation_only_ ? "OBSERVATION_ONLY" : "COMPENSATION_BACKEND_UNAVAILABLE";
  }
}

void WrenchCompensationNode::release_resources()
{
  active_ = false;
  configured_ = false;
  la77_recorder_.reset();
  observation_only_ = false;
  if (diagnostic_timer_) {
    diagnostic_timer_->cancel();
  }
  diagnostic_timer_.reset();
  joint_subscription_.reset();
  channels_.clear();
  diagnostics_.reset();
  joints_.reset();
  joint_history_.clear();
  joints_observation_ = {};
  joint_names_.clear();
  activation_stamp_ = 0;
  last_clock_ = 0;
  clock_resets_ = 0;
}

bool WrenchCompensationNode::observe_clock()
{
  const auto current = now().nanoseconds();
  if (current < last_clock_) {
    reset_observations();
    activation_stamp_ = current;
    ++clock_resets_;
  }
  last_clock_ = current;
  return current >= 0;
}

bool WrenchCompensationNode::accept_stamp(
  Observation & observation, const builtin_interfaces::msg::Time & stamp)
{
  const auto stamp_ns = static_cast<std::int64_t>(stamp.sec) * 1000000000LL + stamp.nanosec;
  const auto current = now().nanoseconds();
  if (
    stamp.sec < 0 || stamp.nanosec >= 1000000000U || stamp_ns < activation_stamp_ ||
    stamp_ns > current || current - stamp_ns > timeout_.count() ||
    (observation.present && stamp_ns <= observation.stamp_ns)) {
    observation.error = "invalid_or_old_stamp";
    ++observation.rejected;
    return false;
  }
  observation.stamp_ns = stamp_ns;
  observation.received = std::chrono::steady_clock::now();
  observation.present = true;
  observation.error.clear();
  ++observation.accepted;
  return true;
}

void WrenchCompensationNode::receive_wrench(std::size_t index, Wrench::ConstSharedPtr message)
{
  if (!active_ || !observe_clock()) {
    return;
  }
  auto & channel = channels_[index];
  const auto & w = message->wrench;
  const std::array<double, 6> values{w.force.x,  w.force.y,  w.force.z,
                                     w.torque.x, w.torque.y, w.torque.z};
  if (
    message->header.frame_id != channel.sensor_frame ||
    !std::all_of(values.begin(), values.end(), [](double value) { return std::isfinite(value); })) {
    channel.wrench.error = "invalid_frame_or_wrench";
    ++channel.wrench.rejected;
    return;
  }
  if (accept_stamp(channel.wrench, message->header.stamp)) {
    channel.measured = std::move(message);
    // 仅转发实际收到的未补偿SI观测；raw计数不能冒充工程量。
    channel.measured_output->publish(*channel.measured);
    process_channel(channel);
  }
}

void WrenchCompensationNode::receive_state(std::size_t index, SensorState::ConstSharedPtr message)
{
  if (!active_ || !observe_clock()) {
    return;
  }
  auto & channel = channels_[index];
  const auto invalid = [&channel]() {
    channel.state.error = "invalid_sensor_state";
    ++channel.state.rejected;
  };
  if (
    message->header.frame_id != channel.sensor_frame || message->joint_names.size() > 256U ||
    message->joint_names.size() != message->interface_values.size() ||
    std::count(message->joint_names.begin(), message->joint_names.end(), channel.sensor_name) !=
      1) {
    invalid();
    return;
  }
  const auto sensor =
    std::find(message->joint_names.begin(), message->joint_names.end(), channel.sensor_name);
  const auto & fields = message->interface_values[static_cast<std::size_t>(
    std::distance(message->joint_names.begin(), sensor))];
  if (
    fields.interface_names.size() > 256U || fields.interface_names.size() != fields.values.size() ||
    std::count(
      fields.interface_names.begin(), fields.interface_names.end(), channel.counter_interface) !=
      1) {
    invalid();
    return;
  }
  const auto field = std::find(
    fields.interface_names.begin(), fields.interface_names.end(), channel.counter_interface);
  const auto value =
    fields.values[static_cast<std::size_t>(std::distance(fields.interface_names.begin(), field))];
  // Largest exactly representable integer; device counter width is not inferred here.
  if (
    !std::isfinite(value) || value < 0 || value > 9007199254740991.0 ||
    std::trunc(value) != value) {
    invalid();
    return;
  }
  std::array<double, 6> raw_values{};
  for (std::size_t raw_index = 0; raw_index < channel.raw_value_interfaces.size(); ++raw_index) {
    const auto & interface = channel.raw_value_interfaces[raw_index];
    if (std::count(fields.interface_names.begin(), fields.interface_names.end(), interface) != 1) {
      invalid();
      return;
    }
    const auto raw = std::find(fields.interface_names.begin(), fields.interface_names.end(), interface);
    const auto raw_value = fields.values[static_cast<std::size_t>(std::distance(fields.interface_names.begin(), raw))];
    if (!std::isfinite(raw_value)) {
      invalid();
      return;
    }
    raw_values[raw_index] = raw_value;
  }
  if (!accept_stamp(channel.state, message->header.stamp)) {
    return;
  }
  const auto counter = static_cast<std::uint64_t>(value);
  const bool new_sample = !channel.counter || counter > *channel.counter;
  if (channel.counter && counter == *channel.counter) {
    ++channel.duplicates;
  } else if (channel.counter && counter < *channel.counter) {
    // Wrap and reset cannot be distinguished before the device contract is confirmed.
    channel.counter_reset = true;
  } else {
    channel.counter_changed = std::chrono::steady_clock::now();
  }
  channel.counter = counter;
  if (channel.counter_history.size() == queue_depth_) {
    channel.counter_history.erase(channel.counter_history.begin());
  }
  channel.counter_history.push_back({channel.state.stamp_ns, generation_, counter});
  if (new_sample && !channel.counter_reset && !channel.raw_value_interfaces.empty()) {
    channel.raw_values = raw_values;
    channel.raw_counter = counter;
    channel.raw_observation = channel.state;
    SensorState observed;
    observed.header = message->header;
    observed.joint_names = {channel.sensor_name};
    observed.interface_values = {fields};
    // 原样保留选中组件的全部字段；不为raw赋予物理单位或补偿资格。
    channel.measured_state_output->publish(observed);
  }
  process_channel(channel);
}

void WrenchCompensationNode::receive_joints(Joints::ConstSharedPtr message)
{
  if (!active_ || !observe_clock()) {
    return;
  }
  const auto invalid = [this]() {
    joints_observation_.error = "invalid_joint_state";
    ++joints_observation_.rejected;
  };
  if (
    message->name.empty() || message->name.size() > 256U ||
    message->name.size() != message->position.size() ||
    (!message->velocity.empty() && message->velocity.size() != message->name.size())) {
    invalid();
    return;
  }
  const std::set<std::string> names(message->name.begin(), message->name.end());
  if (names.size() != message->name.size()) {
    invalid();
    return;
  }
  for (const auto & required : joint_names_) {
    const auto found = std::find(message->name.begin(), message->name.end(), required);
    if (found == message->name.end()) {
      invalid();
      return;
    }
    const auto index = static_cast<std::size_t>(std::distance(message->name.begin(), found));
    if (
      !std::isfinite(message->position[index]) ||
      (!message->velocity.empty() && !std::isfinite(message->velocity[index]))) {
      invalid();
      return;
    }
  }
  if (accept_stamp(joints_observation_, message->header.stamp)) {
    joints_ = std::move(message);
    if (joint_history_.size() == queue_depth_) {
      joint_history_.erase(joint_history_.begin());
    }
    joint_history_.push_back({joints_observation_.stamp_ns, generation_,
      joints_->name, joints_->position, joints_->velocity});
    for (auto & channel : channels_) { process_channel(channel); }
  }
}

void WrenchCompensationNode::handle_session_request(
  std::size_t index, bool validation, Trigger::Response & response)
{
  response.success = false;
  if (!active_ || index >= channels_.size()) {
    response.message = "NODE_NOT_ACTIVE";
    return;
  }
  auto & channel = channels_[index];
  if (!channel.backend) {
    response.message = "COMPENSATION_BACKEND_UNAVAILABLE: " + channel.backend_reason;
    return;
  }
  // 输入门禁关着时不受理：后端手里最多只有门禁关闭前的样本。
  if (channel.counter_reset || observation_status(channel.wrench) != "observed" ||
      observation_status(channel.state) != "observed" ||
      observation_status(joints_observation_) != "observed") {
    response.message = "INPUT_GATE_CLOSED";
    return;
  }
  try {
    std::string reason;
    response.success = validation ? channel.backend->request_validation(reason) :
      channel.backend->request_bias_capture(reason);
    response.message = response.success ?
      (validation ? "VALIDATION_STARTED" : "BIAS_CAPTURE_STARTED") : reason;
  } catch (const std::exception &) {
    response.success = false;
    response.message = "BACKEND_EXCEPTION";
  }
}

std::string WrenchCompensationNode::observation_status(const Observation & observation) const
{
  if (!observation.error.empty()) {
    return observation.error;
  }
  if (!observation.present) {
    return "waiting";
  }
  if (
    std::chrono::steady_clock::now() - observation.received > timeout_ ||
    now().nanoseconds() - observation.stamp_ns > timeout_.count()) {
    return "stale";
  }
  return "observed";
}

void WrenchCompensationNode::publish_diagnostics()
{
  if (!configured_ || !diagnostics_) {
    return;
  }
  if (active_) {
    observe_clock();
  }
  diagnostic_msgs::msg::DiagnosticArray message;
  message.header.stamp = now();
  for (auto & channel : channels_) {
    process_channel(channel);
    diagnostic_msgs::msg::DiagnosticStatus status;
    status.name =
      std::string(get_node_base_interface()->get_fully_qualified_name()) + "/" + channel.name;
    status.hardware_id = channel.sensor_name;
    const auto add = [&status](const std::string & key, const std::string & value) {
      diagnostic_msgs::msg::KeyValue item;
      item.key = key;
      item.value = value;
      status.values.push_back(std::move(item));
    };
    const auto wrench_status = observation_status(channel.wrench);
    const auto state_status = observation_status(channel.state);
    const auto joint_status = observation_status(joints_observation_);
    const bool measured_valid = active_ && channel.measured && wrench_status == "observed";
    const bool raw_valid = active_ && channel.raw_values && !channel.counter_reset &&
      state_status == "observed" && observation_status(channel.raw_observation) == "observed";
    status.level = diagnostic_msgs::msg::DiagnosticStatus::WARN;
    status.message = "INACTIVE";
    if (active_ && observation_only_) {
      status.message = "OBSERVATION_ONLY";
    } else if (active_) {
      status.message = "WAITING_FOR_INPUT";
      if (channel.counter_reset) {
        status.message = "COUNTER_RESET_REQUIRES_REACTIVATION";
      } else if (
        !channel.wrench.error.empty() || !channel.state.error.empty() ||
        !joints_observation_.error.empty()) {
        status.message = "INVALID_INPUT";
      } else if (
        wrench_status == "stale" || state_status == "stale" || joint_status == "stale" ||
        (channel.counter &&
         std::chrono::steady_clock::now() - channel.counter_changed > timeout_)) {
        status.message = "STALE_INPUT";
        status.level = diagnostic_msgs::msg::DiagnosticStatus::STALE;
      } else if (
        wrench_status == "observed" && state_status == "observed" && joint_status == "observed") {
        status.message = channel.processing_reason;
        if (channel.output_valid) { status.level = diagnostic_msgs::msg::DiagnosticStatus::OK; }
      }
    }
    add("observation_only", observation_only_ ? "true" : "false");
    add("output_valid", channel.output_valid ? "true" : "false");
    add("backend", observation_only_ ? "disabled_observation_only" :
      (channel.backend ? "installed_requires_qualification" : "not_installed"));
    add("backend_reason", channel.backend_reason);
    add("alignment", channel.output_valid ? "aligned" : "not_implemented");
    add("calibration", channel.backend ? channel.backend->identity().calibration_id : "not_loaded");
    add("processing_reason", channel.processing_reason);
    if (channel.backend) {
      // 后端会话状态：零偏、采集和验证结果、放行级别。只供显示，资格仍以 output_valid 为准。
      for (const auto & item : channel.backend->session_status()) {
        add("backend_" + item.first, item.second);
      }
    }
    add("session_generation", std::to_string(generation_));
    add("counter_history_size", std::to_string(channel.counter_history.size()));
    add("joint_history_size", std::to_string(joint_history_.size()));
    add("published_stamp_ns", std::to_string(channel.published_stamp_ns));
    add("wrench_input", wrench_status);
    add("sensor_input", state_status);
    add("joint_input", observation_only_ ? "not_required" : joint_status);
    add("sensor_frame", channel.sensor_frame);
    add("tcp_frame", channel.tcp_frame);
    add("sample_counter", channel.counter ? std::to_string(*channel.counter) : "unavailable");
    add("duplicate_counter_samples", std::to_string(channel.duplicates));
    add("clock_resets", std::to_string(clock_resets_));
    add("wrench_samples", std::to_string(channel.wrench.accepted));
    add("wrench_rejected", std::to_string(channel.wrench.rejected));
    add("state_rejected", std::to_string(channel.state.rejected));
    add("joint_rejected", std::to_string(joints_observation_.rejected));
    add("source_stamp_ns", std::to_string(channel.wrench.stamp_ns));
    add("joint_stamp_ns", std::to_string(joints_observation_.stamp_ns));
    add("raw_input_valid", raw_valid ? "true" : "false");
    add("raw_input", channel.raw_value_interfaces.empty() ? "not_configured" :
      (channel.counter_reset ? "counter_reset_requires_reactivation" :
      (state_status != "observed" ? state_status : observation_status(channel.raw_observation))));
    add("counter_reset_latched", channel.counter_reset ? "true" : "false");
    add("raw_sample_counter", channel.raw_counter ? std::to_string(*channel.raw_counter) : "unavailable");
    add("raw_units", "device_raw_unconverted");
    add("measured_input_valid", measured_valid ? "true" : "false");
    add("measured_compensated", "false");
    const auto ros_now = now().nanoseconds();
    const auto steady_now = std::chrono::steady_clock::now();
    const auto add_age = [&](const std::string & prefix, const Observation & observation) {
      add(prefix + "_source_stamp_ns", observation.present ? std::to_string(observation.stamp_ns) : "unavailable");
      add(prefix + "_source_age_ms", observation.present ?
        std::to_string(static_cast<double>(ros_now - observation.stamp_ns) / 1000000.0) : "unavailable");
      add(prefix + "_receive_age_ms", observation.present ?
        std::to_string(std::chrono::duration<double, std::milli>(steady_now - observation.received).count()) : "unavailable");
    };
    add_age("raw", channel.raw_observation);
    add_age("measured", channel.wrench);
    for (std::size_t axis = 0; axis < 6U; ++axis) {
      const auto suffix = std::to_string(axis + 1U);
      add("raw_" + suffix, channel.raw_values ? std::to_string((*channel.raw_values)[axis]) : "unavailable");
      add("raw_interface_" + suffix, channel.raw_value_interfaces.empty() ? "unavailable" : channel.raw_value_interfaces[axis]);
    }
    const std::array<std::string, 6> measured_keys{
      "measured_Fx_N", "measured_Fy_N", "measured_Fz_N",
      "measured_Mx_Nm", "measured_My_Nm", "measured_Mz_Nm"};
    std::array<double, 6> measured_values{};
    if (channel.measured) {
      const auto & w = channel.measured->wrench;
      measured_values = {w.force.x, w.force.y, w.force.z, w.torque.x, w.torque.y, w.torque.z};
    }
    for (std::size_t axis = 0; axis < measured_keys.size(); ++axis) {
      add(measured_keys[axis], channel.measured ? std::to_string(measured_values[axis]) : "unavailable");
    }
    message.status.push_back(std::move(status));
  }
  diagnostics_->publish(message);
}

}  // namespace integ_wrench_compensation
